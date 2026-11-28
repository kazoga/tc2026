import importlib.util
import json
from pathlib import Path
import numpy as np
import pytest
import yaml
from route_survey.storage_core import save
from geo_pose_converter.geo_core import ProjectionConfig
from icart_bringup.recorded_route import inspect_recorded_route
from icart_bringup.session_core import load_session
from route_planner.route_builder import RouteBuilder

ROOT = Path(__file__).resolve().parents[3]

@pytest.fixture
def recorded(tmp_path):
    directory = tmp_path/'record/survey'
    directory.mkdir(parents=True)
    session = directory.parent/'session'
    session.mkdir()
    (session/'hardware.yaml').write_text((ROOT/'src/icart_bringup/params/hardware.yaml').read_text())
    (session/'session.yaml').write_text(yaml.safe_dump(dict(site='inagi', rtk_station='none')))
    rows = [dict(x=x, y=y, yaw=0., right_is_open=0., left_is_open=0., line_is_stop=False,
                 signal_is_stop=False, isnot_skipnum=True) for x,y in [(0,0),(5,0),(5,5)]]
    save(directory, rows, ProjectionConfig(35.65,139.50,0.), np.empty((0,3)), False)
    return directory


def test_reject_active_and_one_point_route(recorded):
    info = inspect_recorded_route(recorded)
    assert info['count'] == 3 and info['start'] == '0' and info['goal'] == '2'
    assert info['unknown_width'] == 3
    metadata = recorded/'survey.json'
    data = json.loads(metadata.read_text());data['active']=True;metadata.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='終了・保存'):
        inspect_recorded_route(recorded)
    data['active']=False;metadata.write_text(json.dumps(data))
    csv = recorded/'fixed/waypoints.csv'
    csv.write_text('\n'.join(csv.read_text().splitlines()[:2])+'\n')
    with pytest.raises(ValueError, match='2点'):
        inspect_recorded_route(recorded)


@pytest.mark.parametrize('automatic', [False, True])
def test_launch_preserves_selected_route_and_waits_for_start(recorded, tmp_path, monkeypatch, automatic):
    from launch import LaunchContext
    spec=importlib.util.spec_from_file_location('recorded_launch',ROOT/'src/icart_bringup/launch/recorded_route.launch.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    packages={'icart_bringup':'icart_bringup','route_planner':'route_planner','fast_lio':'FAST_LIO','livox_ros_driver2':'livox_ros_driver2'}
    monkeypatch.setattr(module,'get_package_share_directory',lambda p:str(ROOT/'src'/packages[p]))
    monkeypatch.setenv('ROS_DOMAIN_ID','0')
    from icart_bringup import record_paths
    monkeypatch.setattr(record_paths,'site_record_root',lambda site:tmp_path/'maps/inagi')
    context=LaunchContext();context.launch_configurations.update(route_directory=str(recorded),output_root='auto' if automatic else str(tmp_path/'runs'), master_forward_m='-0.30')
    action=module.setup(context)[0]
    args=dict(action.launch_arguments)
    assert args['start_ui']=='false' and args['initial_drive_mode']=='autonomous'
    if automatic:
        assert Path(args['session']).parents[2] == tmp_path/'maps/inagi/runs'
    # 自律走行は既定でrosbagを記録する。保存先は媒体を指定できるよう素通しする。
    assert args['record_bag']=='true'
    assert args['bag_directory']==''
    session=load_session(Path(args['session']),'real')
    from geo_pose_converter.geo_core import load_projection_config_from_yaml
    builder=RouteBuilder(session['route_config'],session['csv_base_dir'],
                         projection=load_projection_config_from_yaml(session['projection_params']))
    builder.load()
    route=builder.build_route(session['start_label'],session['goal_label'],[])
    assert len(route.waypoints)==3
    assert session['route_source']==str(recorded)
    params=yaml.safe_load(Path(session['fusion_params']).read_text())['gnss_lio_fusion']['ros__parameters']
    baseline = yaml.safe_load((recorded.parent/'session/hardware.yaml').read_text())['gnss']['slave_behind_master_m']
    assert params['baseline.initial_m']==pytest.approx(baseline)
    assert params['baseline.minimum_m']==pytest.approx(baseline * .7)
    assert params['baseline.maximum_m']==pytest.approx(baseline * 1.3)
    assert params['master_forward_m']==pytest.approx(-.30)
    hardware=yaml.safe_load(Path(session['hardware_config']).read_text())
    from icart_bringup.hardware_core import geometry
    assert geometry(hardware)['slave'][0]==pytest.approx(-.30 - baseline)
    from gnss_lio_fusion.baseline_core import BaselineConfig
    from gnss_lio_fusion.fusion_core import FusionFilter
    config=BaselineConfig(initial_m=params['baseline.initial_m'], minimum_m=params['baseline.minimum_m'], maximum_m=params['baseline.maximum_m'])
    fusion=FusionFilter(baseline=config)
    fusion.advance(0.,np.zeros(3))
    assert fusion.observe_gps(0.,np.zeros(3),4,28,baseline + .0053,.02**2,.5)
    assert fusion.x is not None
    assert Path(session['projection_params']).read_text()==(recorded/'projection.yaml').read_text() or yaml.safe_load(Path(session['projection_params']).read_text())==yaml.safe_load((recorded/'projection.yaml').read_text())


@pytest.mark.parametrize('overrides', [
    {'antenna_baseline_m': 'nan'},
    {'antenna_baseline_m': '3'},
    {'master_forward_m': 'nan'},
    {'localization_mode': 'unknown'},
    {'localization_mode': 'icp', 'icp_map_manifest': '/missing/map.json'},
])
def test_invalid_run_inputs_leave_no_generated_session(recorded, tmp_path, overrides):
    from icart_bringup.record_sessions import prepare_recorded_session
    shares = [ROOT/'src'/name for name in ('icart_bringup', 'route_planner', 'FAST_LIO', 'livox_ros_driver2')]
    root = tmp_path/'runs'
    original = (recorded.parent/'session/hardware.yaml').read_bytes()
    expected = TypeError if 'antenna_baseline_m' in overrides else (ValueError, FileNotFoundError)
    with pytest.raises(expected):
        prepare_recorded_session(shares, route_directory=recorded, output_root=root, **overrides)
    assert not root.exists()
    assert (recorded.parent/'session/hardware.yaml').read_bytes() == original


def test_recording_output_failure_preserves_previous_runs(recorded, tmp_path, monkeypatch):
    from icart_bringup import hardware_core
    from icart_bringup.record_sessions import prepare_recorded_session
    shares = [ROOT/'src'/name for name in ('icart_bringup', 'route_planner', 'FAST_LIO', 'livox_ros_driver2')]
    root = tmp_path/'runs'
    previous = root/'previous'
    previous.mkdir(parents=True)
    (previous/'keep').write_text('original')
    def fail_write(*args, **kwargs):
        raise OSError('disk full')
    monkeypatch.setattr(hardware_core, 'write_yaml', fail_write)
    with pytest.raises(OSError, match='disk full'):
        prepare_recorded_session(shares, route_directory=recorded, output_root=root)
    assert list(root.iterdir()) == [previous]
    assert (previous/'keep').read_text() == 'original'


def test_run_mount_overrides_do_not_change_recorded_hardware(recorded, tmp_path):
    from icart_bringup.hardware_core import read_yaml
    from icart_bringup.record_sessions import prepare_recorded_session
    shares = [ROOT/'src'/name for name in ('icart_bringup', 'route_planner', 'FAST_LIO', 'livox_ros_driver2')]
    source = recorded.parent/'session/hardware.yaml'
    original = source.read_bytes()
    session = prepare_recorded_session(shares, route_directory=recorded, output_root=tmp_path/'runs',
                                      master_forward_m='-0.4')
    hardware = read_yaml(session.parent/'hardware.yaml')
    assert hardware['gnss']['slave_behind_master_m'] == read_yaml(source)['gnss']['slave_behind_master_m']
    assert hardware['gnss']['master_forward_m'] == -.4
    assert source.read_bytes() == original


def test_launch_passes_through_the_bag_destination(recorded, tmp_path, monkeypatch):
    """保存先と記録有無の指定が共通起動へそのまま渡る。

    内蔵ディスクに長時間の走行を書くと容量が尽きるため、運用では外部媒体を指定する。
    """
    from launch import LaunchContext
    spec=importlib.util.spec_from_file_location('recorded_launch2',ROOT/'src/icart_bringup/launch/recorded_route.launch.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    packages={'icart_bringup':'icart_bringup','route_planner':'route_planner','fast_lio':'FAST_LIO','livox_ros_driver2':'livox_ros_driver2'}
    monkeypatch.setattr(module,'get_package_share_directory',lambda p:str(ROOT/'src'/packages[p]))
    monkeypatch.setenv('ROS_DOMAIN_ID','0')
    context=LaunchContext()
    context.launch_configurations.update(route_directory=str(recorded),
                                         output_root=str(tmp_path/'runs'),
                                         master_forward_m='',
                                         record_bag='false',
                                         bag_directory=str(tmp_path/'media'))

    args=dict(module.setup(context)[0].launch_arguments)

    assert args['record_bag']=='false'
    assert args['bag_directory']==str(tmp_path/'media')


def test_icp_rtk_primary_and_measured_mount_propagate_to_localization_settings(recorded, tmp_path):
    import hashlib
    from icart_bringup.localization_config import localization_settings
    from icart_bringup.record_sessions import prepare_recorded_session
    map_dir = tmp_path/'map'
    map_dir.mkdir()
    np.save(map_dir/'points.npy', np.zeros((120, 3)))
    np.save(map_dir/'anchors.npy', np.tile(np.eye(4), (2, 1, 1)))
    proj = yaml.safe_load((recorded/'projection.yaml').read_text())['/**']['ros__parameters']
    manifest = dict(schema=1, projection=proj)
    for key, filename in [('points', 'points.npy'), ('base_anchors', 'anchors.npy')]:
        manifest[key] = dict(path=filename, sha256=hashlib.sha256((map_dir/filename).read_bytes()).hexdigest())
    manifest_path = map_dir/'map_manifest.json'
    manifest_path.write_text(json.dumps(manifest))

    shares = [ROOT/'src'/name for name in ('icart_bringup', 'route_planner', 'FAST_LIO', 'livox_ros_driver2')]
    session_path = prepare_recorded_session(
        shares, route_directory=recorded, output_root=tmp_path/'runs',
        master_forward_m='-0.044',
        localization_mode='icp', icp_map_manifest=str(manifest_path),
        rtk_primary='true',
    )
    data = load_session(session_path, 'real')
    assert data['icp_rtk_primary'] is True
    mode, params = localization_settings(data)
    assert mode == 'icp'
    assert params['rtk_primary.enabled'] is True
    assert 'rtk_primary.baseline_nominal_m' not in params
    assert params['antenna_xyz'][0] == pytest.approx(-0.044)
