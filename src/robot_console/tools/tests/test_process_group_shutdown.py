"""実際の無害な親子プロセスで残存と非同期停止を確認する。"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import pytest

from robot_console.core.launch_manager import LaunchManager
from robot_console.core.launch_profile import LaunchProfile
from robot_console.utils import NodeLaunchStatus

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='Linux process groups')


def wait_until(predicate, timeout=12):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, 'process lifecycle timed out'
        time.sleep(0.02)


@pytest.mark.parametrize('parent_exits_first', [False, True])
def test_orphan_child_is_stopped_and_restart_remains_managed(tmp_path, monkeypatch, parent_exits_first):
    child_file = tmp_path / 'child.pid'
    # 子は INT/TERM を無視し、親は通常停止する。専用グループ以外は操作しない。
    child_code = "import os,signal,time; from pathlib import Path; signal.signal(signal.SIGINT,signal.SIG_IGN); signal.signal(signal.SIGTERM,signal.SIG_IGN); Path(%r).write_text(str(os.getpid())); time.sleep(60)" % str(child_file)
    parent_code = "import subprocess,sys,time; subprocess.Popen([sys.executable,'-c',%r]); time.sleep(%s)" % (child_code, '0.5' if parent_exits_first else '60')
    command = [sys.executable, '-c', parent_code]
    monkeypatch.setattr('robot_console.core.launch_manager.build_launch_args', lambda *a, **kw: command)
    events = []
    manager = LaunchManager(lambda *event: events.append(event), lambda *args: None)
    profile = LaunchProfile('test', 'test', 'test', 'test', 'test.launch.py')
    try:
        manager.launch(profile)
        process = manager._processes['test']
        wait_until(child_file.exists)
        if parent_exits_first:
            wait_until(lambda: process.poll() is not None)
            assert manager.is_running('test'), 'orphan must remain tracked'
        start = time.monotonic()
        manager.request_stop('test')
        manager.request_stop('test')
        assert time.monotonic() - start < 0.3
        wait_until(lambda: not manager.is_running('test'))
        assert not manager._group_alive(process)
        assert any(e[0]=='test' and e[1]==NodeLaunchStatus.STOPPED for e in events)
        command[:] = [sys.executable, '-c', 'import time; time.sleep(60)']
        manager.launch(profile)
        replacement = manager._processes['test']
        manager.shutdown()
        assert replacement.poll() is not None
        assert not manager.is_running('test')
        with pytest.raises(RuntimeError, match='終了処理中'):
            manager.launch(profile)
    finally:
        manager.shutdown()
        for proc in (locals().get('process'), locals().get('replacement')):
            if proc is not None:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=3)


def test_shutdown_stops_main_and_simulator_processes(monkeypatch):
    command = [sys.executable, '-c', 'import time; time.sleep(60)']
    monkeypatch.setattr('robot_console.core.launch_manager.build_launch_args', lambda *a, **kw: command)
    monkeypatch.setattr('robot_console.core.launch_manager.build_simulator_launch_args', lambda *a, **kw: command)
    manager = LaunchManager(lambda *args: None, lambda *args: None)
    profile = LaunchProfile('test', 'test', 'test', 'test', 'test.launch.py', simulator_launch_file='sim.launch.py')
    try:
        manager.launch(profile, simulator_enabled=True)
        processes = [manager._processes['test'], manager._sim_processes['test']]
        manager.shutdown()
        assert all(p.poll() is not None and not manager._group_alive(p) for p in processes)
    finally:
        manager.shutdown()


def test_core_shutdown_stops_launches_before_closing_recording():
    from robot_console.core.console_core import ConsoleCore
    from types import SimpleNamespace
    events = []
    core = ConsoleCore.__new__(ConsoleCore)
    core.launch_manager = SimpleNamespace(shutdown=lambda: events.append('launches'))
    core.bag_recorder = SimpleNamespace(close=lambda: events.append('recording'))
    core.shutdown()
    assert events == ['launches', 'recording']


def test_delayed_stop_worker_does_not_stop_replacement(monkeypatch):
    command = [sys.executable, '-c', 'import time; time.sleep(60)']
    monkeypatch.setattr('robot_console.core.launch_manager.build_launch_args', lambda *a, **kw: command)
    manager = LaunchManager(lambda *args: None, lambda *args: None)
    profile = LaunchProfile('test', 'test', 'test', 'test', 'test.launch.py')
    release, entered = threading.Event(), threading.Event()
    stop_owned = manager._stop_owned

    def delayed(*args):
        if threading.current_thread() is not threading.main_thread():
            entered.set()
            assert release.wait(timeout=5)
        stop_owned(*args)

    monkeypatch.setattr(manager, '_stop_owned', delayed)
    try:
        manager.launch(profile)
        manager.request_stop('test')
        assert entered.wait(timeout=2)
        worker = manager._stop_threads['test']
        manager.stop('test')
        manager.launch(profile)
        replacement = manager._processes['test']
        release.set()
        worker.join(timeout=2)
        assert not worker.is_alive()
        assert replacement.poll() is None
        assert manager.is_running('test')
    finally:
        release.set()
        manager.shutdown()


def test_core_rejects_conflicting_launch_while_failed_stop_has_remaining_pid(monkeypatch):
    from robot_console.core.console_core import ConsoleCore
    core = ConsoleCore()
    state = core._launch_states['icart_real_survey']
    state.status = NodeLaunchStatus.ERROR
    state.process_id = 123
    launched = []
    monkeypatch.setattr(core.launch_manager, 'launch', lambda *args, **kwargs: launched.append(args))
    core.request_launch('icart_icp_route')
    assert not launched
    assert '構成が重複' in core._launch_states['icart_icp_route'].error_message
