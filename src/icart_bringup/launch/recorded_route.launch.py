"""GUIで選択した記録経路を実機自律走行へ渡す。起動後は開始操作を待つ。"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from icart_bringup.record_sessions import prepare_recorded_session
from icart_bringup.session_core import validate_domain


def setup(context):
    validate_domain({}, 'real', int(os.environ.get('ROS_DOMAIN_ID', '0')))
    shares = [Path(get_package_share_directory(p)) for p in
              ['icart_bringup', 'route_planner', 'fast_lio', 'livox_ros_driver2']]
    session = prepare_recorded_session(shares,
        route_directory=LaunchConfiguration('route_directory').perform(context).strip(),
        output_root=LaunchConfiguration('output_root').perform(context),
        master_forward_m=context.launch_configurations.get('master_forward_m', ''),
        localization_mode=context.launch_configurations.get('localization_mode', 'gnss'),
        icp_map_manifest=context.launch_configurations.get('icp_map_manifest', '').strip(),
        icp_backend_python_path=context.launch_configurations.get('icp_backend_python_path', '').strip(),
        rtk_primary=context.launch_configurations.get('rtk_primary', 'false'),
        task_a_enabled=context.launch_configurations.get('task_a_enabled', 'false'))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(shares[0]/'launch/bringup.launch.py')),
        launch_arguments={'environment': 'real', 'session': str(session),
                          'start_ui': 'false', 'initial_drive_mode': 'autonomous',
                          'start_teleop': 'true', 'joy_input': 'joy_node',
                          # 記録は既定で行う。保存先は媒体を指定できるよう引数で渡す。
                          'record_bag': context.launch_configurations.get('record_bag', 'true'),
                          'bag_directory': context.launch_configurations.get('bag_directory', ''),
                          }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('route_directory', default_value=''),
        DeclareLaunchArgument('localization_mode', default_value='gnss', choices=['gnss', 'icp']),
        DeclareLaunchArgument('icp_map_manifest', default_value=''),
        DeclareLaunchArgument('icp_backend_python_path', default_value=''),
        DeclareLaunchArgument('rtk_primary', default_value='false', choices=['true', 'false'],
                              description='ICP走行でRTK良質時はRTKを主自己位置とし、非FIX時はICPで補完する'),
        DeclareLaunchArgument('task_a_enabled', default_value='false', choices=['true', 'false'],
                              description='保存経路の課題Aグラフを通り、同じ入口から記録経路へ戻る'),
        DeclareLaunchArgument('master_forward_m', default_value='', description='車輪中心からの主アンテナ前後位置m。後方は負。空欄は採取時の位置を継承'),
        DeclareLaunchArgument('output_root', default_value='auto'),
        DeclareLaunchArgument('record_bag', default_value='true', choices=['true', 'false'],
                              description='走行のrosbagを自動記録する'),
        DeclareLaunchArgument('bag_directory', default_value='',
                              description='bagの保存先。空は今回の走行記録内のbags'),
        OpaqueFunction(function=setup)])
