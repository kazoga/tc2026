"""GUIで選んだ場所から実機の手動採取設定を生成して起動する。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from icart_bringup.record_sessions import prepare_survey_session
from icart_bringup.session_core import validate_domain
import os


def setup(context):
    validate_domain({}, 'real', int(os.environ.get('ROS_DOMAIN_ID', '0')))
    shares = [Path(get_package_share_directory(p)) for p in
              ['icart_bringup', 'route_planner', 'fast_lio', 'livox_ros_driver2']]
    session = prepare_survey_session(shares,
        site=LaunchConfiguration('site').perform(context),
        station=LaunchConfiguration('station').perform(context),
        output_root=LaunchConfiguration('output_root').perform(context),
        localization_mode=LaunchConfiguration('localization_mode').perform(context),
        ntrip_config=context.launch_configurations.get('ntrip_config', ''),
        master_height_ground_m=context.launch_configurations.get('master_height_ground_m', ''))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(shares[0] / 'launch/survey.launch.py')),
        launch_arguments={'environment': 'real', 'session': str(session),
                          'output': str(session.parent.parent/'survey'), 'start_ui': 'false',
                          'record_bag': context.launch_configurations.get('record_bag', 'false'),
                          'joy_input': 'joy_node'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('site', default_value='場所を選択'),
        DeclareLaunchArgument('station', default_value='地域の既定局'),
        DeclareLaunchArgument('ntrip_config', default_value=''),
        DeclareLaunchArgument('master_height_ground_m', default_value='', description='地面から主アンテナ基準点までの実測高さm。空欄は既存設定を継承'),
        DeclareLaunchArgument('record_bag', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('localization_mode', default_value='gnss', choices=['gnss']),
        DeclareLaunchArgument('output_root', default_value='auto', description='auto: maps/場所/日時へ保存。指定時はその親ディレクトリを使用'),
        OpaqueFunction(function=setup)])
