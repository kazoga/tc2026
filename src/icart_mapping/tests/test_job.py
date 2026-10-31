import json
from pathlib import Path
import sqlite3
import sys
import threading
import os
import signal
import subprocess
import time

import pytest
import yaml

from icart_mapping import job


def process_is_running(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().split(')')[-1].split()[0] != 'Z'
    except (FileNotFoundError, ProcessLookupError):
        return False


def bag_fixture(tmp_path):
    bag = tmp_path/'bag with spaces'
    bag.mkdir()
    with sqlite3.connect(bag/'data.db3') as db:
        db.execute('create table topics(name text,type text)')
        db.executemany('insert into topics values(?,?)', job.REQUIRED.items())
    (bag/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': dict(
        storage_identifier='sqlite3', relative_file_paths=['data.db3'], duration={'nanoseconds':1000000000})}))
    return bag


def test_selected_bag_is_read_only_and_all_required_types_are_checked(tmp_path):
    bag = bag_fixture(tmp_path)
    before = (bag/'data.db3').read_bytes()
    summary = job.inspect_bag(bag)
    assert summary['duration_s'] == 1.
    assert summary['files'][0]['path'] == str(bag/'data.db3')
    assert (bag/'data.db3').read_bytes() == before
    with sqlite3.connect(bag/'data.db3') as db:
        db.execute('update topics set type=? where name=?', ('wrong/type', '/rtk_gps/fix'))
    with pytest.raises(ValueError, match='メッセージ型'):
        job.inspect_bag(bag)


def test_missing_topic_and_missing_partition_are_rejected(tmp_path):
    bag = bag_fixture(tmp_path)
    with sqlite3.connect(bag/'data.db3') as db:
        db.execute('delete from topics where name=?', ('/lio/odometry_raw',))
    with pytest.raises(ValueError, match='odometry_raw'):
        job.inspect_bag(bag)
    (bag/'data.db3').unlink()
    with pytest.raises(ValueError, match='ファイル'):
        job.inspect_bag(bag)


def test_path_outside_bag_is_rejected(tmp_path):
    bag = bag_fixture(tmp_path)
    (bag/'data.db3').rename(tmp_path/'data.db3')
    path = bag/'metadata.yaml'
    value = yaml.safe_load(path.read_text())
    value['rosbag2_bagfile_information']['relative_file_paths'] = ['../data.db3']
    path.write_text(yaml.safe_dump(value))
    with pytest.raises(ValueError, match='不正'):
        job.inspect_bag(bag)


def test_local_worker_keeps_venv_and_paths_without_shell_interpolation(tmp_path):
    path = tmp_path/'job.json'
    path.write_text(json.dumps({'python': '/some venv/bin/python3'}))
    command = job.worker_command(path)
    assert command[:2] == ['/some venv/bin/python3', '-u']
    assert command[2].endswith('/pipeline/worker.py')
    assert len(command) == 3
    environment = job.worker_environment(path)
    assert environment['ICART_MAPPING_CONFIG'] == str(path)
    assert environment['MPLCONFIGDIR'] == str(tmp_path/'cache/matplotlib')
    assert environment.get('HOME') == os.environ.get('HOME')
    assert not any(x in command for x in ('bwrap', 'bash', '-c', 'ros2'))


def test_supervisor_failure_and_cancellation_never_mark_complete(tmp_path, monkeypatch):
    path = tmp_path/'job.json'
    path.write_text('{}')
    job.atomic_json(tmp_path/'status.json', dict(state='running', phase='test', percent=10))
    monkeypatch.setattr(job, 'worker_command', lambda _: [sys.executable, '-c', 'raise SystemExit(4)'])
    assert job.run(path) == 1
    assert json.loads((tmp_path/'status.json').read_text())['state'] == 'failed'
    job.atomic_json(tmp_path/'status.json', dict(state='running', phase='test', percent=10))
    monkeypatch.setattr(job, 'worker_command', lambda _: [sys.executable, '-c', 'import time; time.sleep(30)'])
    timer = threading.Timer(.25, lambda: os.kill(os.getpid(), signal.SIGTERM))
    timer.start()
    try:
        assert job.run(path) == 130
    finally:
        timer.cancel()
    assert json.loads((tmp_path/'status.json').read_text())['state'] == 'cancelled'


@pytest.mark.parametrize('descendant', [False, True])
def test_cancellation_reaps_term_resistant_worker_group_without_waiting_for_output(tmp_path, descendant):
    """無出力のworker・leader終了後の子孫の両方を有限時間で回収する。"""
    path = tmp_path/'job.json'
    path.write_text('{}')
    job.atomic_json(tmp_path/'status.json', dict(state='running'))
    pid_file = tmp_path/'worker.pid'
    child = (
        'import os, signal, sys, time; from pathlib import Path; '
        'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
        'Path(sys.argv[1]).write_text(str(os.getpid())); time.sleep(30)'
    )
    worker = (
        'import subprocess, sys, time; '
        f'subprocess.Popen([sys.executable, "-c", {child!r}, sys.argv[1]]); time.sleep(30)'
        if descendant else child
    )
    supervisor = (
        'import sys; sys.path.insert(0, sys.argv[3]); from icart_mapping import job; '
        'job.WORKER_STOP_GRACE_SEC=.1; '
        'job.worker_command=lambda _: [sys.executable, "-c", sys.argv[4], sys.argv[2]]; '
        'raise SystemExit(job.run(sys.argv[1]))'
    )
    process = subprocess.Popen(
        [sys.executable, '-c', supervisor, str(path), str(pid_file),
         str(Path(job.__file__).parents[1]), worker],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
    )
    worker_pid = None
    try:
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            try:
                worker_pid = int(pid_file.read_text())
                break
            except (FileNotFoundError, ValueError):
                time.sleep(.01)
        assert worker_pid is not None, 'dummy worker did not start'
        process.terminate()
        code = process.wait(timeout=2)
        assert code == 130, process.communicate()
        assert json.loads((tmp_path/'status.json').read_text())['state'] == 'cancelled'
        deadline = time.monotonic()+.5
        while process_is_running(worker_pid) and time.monotonic() < deadline:
            time.sleep(.01)
        assert not process_is_running(worker_pid)
    finally:
        if worker_pid is not None:
            try:
                os.killpg(os.getpgid(worker_pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
        if process.poll() is None:
            process.kill()
            process.wait(timeout=2)
        process.communicate(timeout=2)


def test_supervisor_keeps_partial_utf8_log_output(tmp_path, monkeypatch):
    path = tmp_path/'job.json'
    path.write_text('{}')
    job.atomic_json(tmp_path/'status.json', dict(state='complete'))
    command = (
        'import os, time; text="作成完了".encode(); '
        'os.write(1,text[:1]); time.sleep(.1); os.write(1,text[1:])'
    )
    monkeypatch.setattr(job, 'worker_command', lambda _: [sys.executable, '-c', command])
    assert job.run(path) == 0
    assert (tmp_path/'build.log').read_text() == '作成完了'


def test_mapping_geometry_matches_recorded_vehicle_transform():
    import numpy as np
    from icart_mapping.mount import geometry
    from scipy.spatial.transform import Rotation
    hardware = dict(mid360=dict(xyz=[0, 0, .414], rpy_deg=[-.6, 26.9, 0],
                               lidar_in_imu_xyz=[-.011, -.02329, .04412]),
                    gnss=dict(master_above_lidar_m=.15, master_forward_m=-.3))
    value = geometry(hardware)
    r = Rotation.from_euler('xyz', hardware['mid360']['rpy_deg'], degrees=True).as_matrix()
    np.testing.assert_allclose(r.T @ (np.array(value['master'])-value['imu']),
                               r.T @ np.array([-.3, 0, .15])+hardware['mid360']['lidar_in_imu_xyz'])
    hardware['mid360']['xyz'][0] = float('nan')
    with pytest.raises(ValueError):
        geometry(hardware)


def test_real_local_worker_rejects_changed_input_without_modifying_it(tmp_path):
    bag = bag_fixture(tmp_path)
    before = (bag/'data.db3').read_bytes()
    path = tmp_path/'job.json'
    job.atomic_json(path, dict(
        python=sys.executable, directory=str(tmp_path),
        bag=dict(directory=str(bag), metadata_sha256='changed')))
    job.atomic_json(tmp_path/'status.json', dict(state='queued'))
    assert job.run(path) == 1
    status = json.loads((tmp_path/'status.json').read_text())
    assert status['state'] == 'failed'
    assert 'metadataが選択後に変更' in status['error']
    assert (bag/'data.db3').read_bytes() == before


def test_empty_mapping_fields_use_recorded_context_instead_of_cwd(tmp_path):
    bag = tmp_path/'bags/log'; bag.mkdir(parents=True)
    session = tmp_path/'session'; session.mkdir()
    for key in ('projection', 'hardware'):
        (session/(key+'.yaml')).write_text('test')
    values = job.resolve_recorded_inputs(dict(bag=str(bag), projection='', hardware=''))
    assert values['projection'] == str(session/'projection.yaml')
    assert values['hardware'] == str(session/'hardware.yaml')
    custom = tmp_path/'external/log'; custom.mkdir(parents=True)
    Path(str(custom)+'.context.json').write_text(json.dumps(dict(session=str(session))))
    assert job.resolve_recorded_inputs(dict(bag=str(custom)))['hardware'] == str(session/'hardware.yaml')


def test_missing_mapping_fields_report_specific_yaml_without_errno21(tmp_path):
    bag = tmp_path/'bags/log'; bag.mkdir(parents=True)
    with pytest.raises(ValueError, match='projection.yaml'):
        job.resolve_recorded_inputs(dict(bag=str(bag), projection=str(tmp_path)))
