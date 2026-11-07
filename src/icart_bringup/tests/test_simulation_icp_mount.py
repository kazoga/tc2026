"""模擬センサと実機ICPの共通取付・地図検査。ROSノードは起動しない。"""
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from icart_bringup.hardware_core import geometry, read_yaml, validate_runtime
from icart_bringup.localization_config import localization_settings
from icart_bringup.session_core import load_session, prepare
from icart_bringup.simulation_sensors import sensor_documents


def session_fixture(tmp_path):
    projection = dict(origin_latitude=36., origin_longitude=140., origin_altitude=0.,
                      map_yaw_offset_rad=0., map_frame_id='map', earth_frame_id='earth',
                      datum='WGS84', projection_id='fixture')
    trial = tmp_path/'trial'
    trial.mkdir()
    mount = dict(lio_mount_roll_deg=0., lio_mount_pitch_deg=26.9, lio_mount_yaw_deg=0.,
                 lio_height_m=.6, master_height_m=.7, baseline_m=.5)
    (trial/'trial.json').write_text(json.dumps(dict(scenario='recorded_map',
        projection=projection, simulation_mount=mount)))
    (trial/'trial.sdf').write_text('<sdf><world/></sdf>')
    (trial/'world.json').write_text('{}')
    (trial/'route.csv').write_text('label,x,y,z,q1,q2,q3,q4\n0,0,0,0,0,0,0,1\n1,1,0,0,0,0,0,1\n')
    map_dir = tmp_path/'map'
    map_dir.mkdir()
    np.save(map_dir/'points.npy', np.zeros((120, 3)))
    np.save(map_dir/'anchors.npy', np.tile(np.eye(4), (2, 1, 1)))
    manifest = dict(schema=1, projection=projection)
    for key, filename in [('points', 'points.npy'), ('base_anchors', 'anchors.npy')]:
        manifest[key] = dict(path=filename, sha256=hashlib.sha256((map_dir/filename).read_bytes()).hexdigest())
    (map_dir/'map_manifest.json').write_text(json.dumps(manifest))
    output = tmp_path/'session'
    prepare(trial, output)
    (output/'icp.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'base_imu_xyz': [9., 9., 9.]}}}))
    data = read_yaml(output/'session.yaml')
    data.update(localization_mode='icp', icp_map_manifest='../map/map_manifest.json', icp_params='icp.yaml')
    (output/'session.yaml').write_text(yaml.safe_dump(data))
    return output, trial, map_dir


def test_simulation_session_resolves_geometry_and_icp_paths_without_real_hardware(tmp_path):
    output, _, map_dir = session_fixture(tmp_path)
    data = load_session(output/'session.yaml', 'simulation')
    assert data['hardware_config'] == str(output/'simulation_hardware.yaml')
    assert data['icp_params'] == str(output/'icp.yaml')
    assert data['icp_map_manifest'] == str(map_dir/'map_manifest.json')
    hardware = read_yaml(Path(data['hardware_config']))
    assert hardware['simulation_only']
    assert hardware['mid360']['lidar_in_imu_xyz'] == [0., 0., 0.]
    assert not any('serial_port' in value for value in hardware.values() if isinstance(value, dict))
    geo = geometry(hardware)
    assert geo == read_yaml(output/'geometry.yaml')
    mode, icp = localization_settings(data)
    assert mode == 'icp' and icp['map_manifest'] == str(map_dir/'map_manifest.json')
    assert icp['base_imu_xyz'] == [0., 0., .6]
    assert icp['base_imu_rpy_deg'] == [0., 26.9, 0.]
    assert icp['antenna_xyz'] == [0., 0., .7]
    assert icp['gnss_heading_offset_deg'] == 180.
    assert icp['gnss_seed_quality'] == 'fix_hdop'
    assert not any(key.startswith('quality.') for key in icp)
    fusion = read_yaml(output/'fusion.yaml')['/**']['ros__parameters']
    assert [fusion['lio_'+axis] for axis in ['forward_m', 'left_m', 'height_m']] == icp['base_imu_xyz']
    assert [fusion['lio_mount_'+axis+'_deg'] for axis in ['roll', 'pitch', 'yaw']] == icp['base_imu_rpy_deg']
    assert [fusion['master_'+axis] for axis in ['forward_m', 'left_m', 'height_m']] == icp['antenna_xyz']
    assert data['baseline_nominal_m'] == geo['baseline_m'] == .5
    with pytest.raises(ValueError, match='実機ドライバ'):
        validate_runtime(hardware)


def test_real_mount_cannot_be_reused_for_the_different_simulation_sensors(tmp_path):
    output, _, _ = session_fixture(tmp_path)
    hardware = read_yaml(Path(__file__).parents[1]/'params/hardware.yaml')
    (output/'simulation_hardware.yaml').write_text(yaml.safe_dump(hardware))
    with pytest.raises(ValueError, match='取付が一致しない'):
        load_session(output/'session.yaml', 'simulation')


def test_simulation_icp_reuses_manifest_projection_and_hash_checks(tmp_path):
    output, _, map_dir = session_fixture(tmp_path)
    data = load_session(output/'session.yaml', 'simulation')
    filename = map_dir/'map_manifest.json'
    manifest = json.loads(filename.read_text())
    manifest['projection']['origin_latitude'] += .1
    filename.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match='projection mismatch'):
        localization_settings(data)
    manifest['projection']['origin_latitude'] -= .1
    filename.write_text(json.dumps(manifest))
    with (map_dir/'points.npy').open('ab') as stream:
        stream.write(b'changed')
    with pytest.raises(ValueError, match='hash mismatch'):
        localization_settings(data)


def test_invalid_simulation_mount_is_rejected_before_session_creation(tmp_path):
    _, trial, _ = session_fixture(tmp_path)
    metadata = json.loads((trial/'trial.json').read_text())
    metadata['simulation_mount']['lio_height_m'] = float('nan')
    (trial/'trial.json').write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='有限'):
        prepare(trial, tmp_path/'invalid')
    assert not (tmp_path/'invalid').exists()
    with pytest.raises(ValueError, match='GNSS simulator'):
        sensor_documents({'master_height_m': 1.})


def test_shared_geometry_supports_independent_antenna_lateral_offset():
    hardware, _, _ = sensor_documents({'lio_left_m': .1, 'lio_mount_pitch_deg': 26.9})
    assert geometry(hardware)['imu'][1] == .1
    assert geometry(hardware)['master'][1] == 0.


def test_simulation_launch_uses_real_icp_node_and_computed_mount_after_optional_params(monkeypatch, tmp_path):
    from launch import LaunchContext
    output, _, _ = session_fixture(tmp_path)
    filename = Path(__file__).parents[1]/'launch/bringup.launch.py'
    spec = importlib.util.spec_from_file_location('simulation_icp_launch', filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'validate_domain', lambda *_: None)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(tmp_path))
    captured = []
    original = module.Node
    def capture(**kwargs):
        captured.append(kwargs)
        return original(**kwargs)
    monkeypatch.setattr(module, 'Node', capture)
    context = LaunchContext()
    context.launch_configurations.update(environment='simulation', session=str(output/'session.yaml'),
        initial_drive_mode='autonomous', start_ui='false', fusion_log='')
    module.setup(context)
    icp = next(node for node in captured if node['package'] == 'icp_localization')
    assert icp['executable'] == 'localization_node'
    assert icp['parameters'][0] == str(output/'icp.yaml')
    assert icp['parameters'][2]['base_imu_xyz'] == [0., 0., .6]
    assert icp['parameters'][-1] == {'use_sim_time': True}
    assert not any(node['package'] in ['gnss_lio_fusion', 'ypspur_ros2', 'livox_ros_driver2',
                                      'rtk_gps_um982', 'urg_node'] for node in captured)
    gnss = next(node for node in captured if node['executable'] == 'gnss_simulator_node.py')
    assert gnss['parameters'][1]['baseline_nominal_m'] == .5
