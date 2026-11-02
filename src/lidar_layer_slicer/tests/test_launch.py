"""実センサを起動せず、入力型と模擬時計の選択がノードへ渡ることを確認する。"""
import importlib.util
from pathlib import Path

import pytest


@pytest.mark.parametrize('message_type,sim_time', [('custom', 'false'), ('pointcloud2', 'true')])
def test_launch_selects_input_type_and_clock(monkeypatch, message_type, sim_time):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node

    path = Path(__file__).parents[1]/'launch/lidar_layer_slicer.launch.py'
    spec = importlib.util.spec_from_file_location('slicer_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    captured = []

    class CaptureNode(Node):
        def __init__(self, **kwargs):
            captured.append(kwargs)
            super().__init__(**kwargs)

    monkeypatch.setattr(module, 'Node', CaptureNode)
    description = module.generate_launch_description()
    names = {action.name for action in description.entities if isinstance(action, DeclareLaunchArgument)}
    assert {'cloud_message_type', 'use_sim_time'} <= names
    context = LaunchContext()
    context.launch_configurations.update(cloud_message_type=message_type, use_sim_time=sim_time)
    parameters = captured[0]['parameters'][-1]
    assert parameters['cloud_message_type'].perform(context) == message_type
    assert parameters['use_sim_time'].perform(context) == sim_time
