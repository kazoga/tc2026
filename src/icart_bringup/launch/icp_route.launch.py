"""記録ルートをICP主体で走行する。GNSS版と同じ経路ディレクトリを選ぶ。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults = dict(route_directory='/home/nkb/colcon_ws/maps/tsukuba2026_registered_5m/route',
                    icp_map_manifest='/home/nkb/colcon_ws/maps/tsukuba2026_base/map_manifest.json',
                    icp_backend_python_path='/home/nkb/colcon_ws_experiments/glim_runtime/python',
                    rtk_primary='false',
                    task_a_enabled='false',
                    master_forward_m='-0.044',
                    output_root='auto',
                    record_bag='true', bag_directory='')
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('icart_bringup'))/'launch/recorded_route.launch.py')),
            launch_arguments=dict({k: LaunchConfiguration(k) for k in defaults},
                                  localization_mode='icp').items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('traffic_signal_recognizer')) /
            'launch/traffic_signal_perception.launch.py'))),
    ])
