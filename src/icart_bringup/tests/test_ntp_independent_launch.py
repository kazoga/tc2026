"""Inspect the launch graph without starting any ROS node or robot driver."""
import importlib.util
from pathlib import Path

import pytest


@pytest.mark.parametrize('drive_mode', ['manual', 'autonomous'])
def test_real_launch_has_no_clock_wait_or_clock_exit_handler(monkeypatch, tmp_path, drive_mode):
    from launch import LaunchContext
    from launch.actions import ExecuteProcess, IncludeLaunchDescription
    from launch_ros.actions import Node

    filename = Path(__file__).parents[1]/'launch/bringup.launch.py'
    spec = importlib.util.spec_from_file_location('ntp_independent_bringup', filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    data = dict(projection_params='projection.yaml', route_config='route.yaml',
                csv_base_dir=str(tmp_path), goal_label='10',
                hardware_config=str(tmp_path/'hardware.yaml'), hardware_launch='hardware.launch.py')
    monkeypatch.setattr(module, 'load_session', lambda *_: data)
    monkeypatch.setattr(module, 'validate_domain', lambda *_: None)
    monkeypatch.setattr(module, 'validate_runtime', lambda *_: None)
    monkeypatch.setattr(module, 'read_yaml', lambda *_: dict(joy=dict(enable_button=4, ps_button=10)))
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(tmp_path))
    handlers = []
    handler = module.OnProcessExit
    def capture(**kwargs):
        handlers.append(kwargs)
        return handler(**kwargs)
    monkeypatch.setattr(module, 'OnProcessExit', capture)
    context = LaunchContext()
    context.launch_configurations.update(environment='real', session='session.yaml',
        initial_drive_mode=drive_mode, start_ui='false', fusion_log='')
    actions = module.setup(context)

    nodes = [a for a in actions if isinstance(a, Node)]
    assert any(n.node_package == 'fast_lio' for n in nodes)
    assert sum(n.node_package == 'drive_mode_manager' for n in nodes) == 2
    assert any(n.node_package == 'robot_navigator' for n in nodes)
    helpers = [a for a in actions if isinstance(a, ExecuteProcess) and not isinstance(a, Node)]
    assert len(helpers) == 1
    command = ' '.join(''.join(part.text for part in arg) for arg in helpers[0].cmd)
    assert 'icart_bringup.bag_record' in command and '--session session.yaml' in command
    assert 'clock' not in command
    assert all(h['target_action'] in nodes for h in handlers)
    assert all(not callable(h['on_exit']) for h in handlers)
    hardware = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    assert len(hardware) == 1
    assert dict(hardware[0].launch_arguments) == {'hardware_config': data['hardware_config']}


def test_hardware_starts_gnss_and_lidar_once_without_sync_wait(monkeypatch):
    import yaml
    from launch import LaunchContext
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node

    package = Path(__file__).parents[1]
    spec = importlib.util.spec_from_file_location('ntp_independent_hardware', package/'launch/hardware.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = yaml.safe_load((package/'params/hardware.yaml').read_text())
    config['camera']['enabled'] = False
    monkeypatch.setattr(module, 'read_yaml', lambda _: config)
    monkeypatch.setattr(module, 'validate_runtime', lambda _: None)
    monkeypatch.setattr(module, 'coordinator_parameter', lambda _: Path('wheel.param'))
    context = LaunchContext()
    context.launch_configurations['hardware_config'] = '/unused/hardware.yaml'
    actions = module.setup(context)
    packages = [a.node_package for a in actions if isinstance(a, Node)]
    assert packages.count('rtk_gps_um982') == 1
    assert packages.count('livox_ros_driver2') == 1
    # The only plain process is the wheel coordinator, not a clock monitor.
    assert sum(isinstance(a, ExecuteProcess) and not isinstance(a, Node) for a in actions) == 1
