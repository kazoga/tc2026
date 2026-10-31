"""GUIで選んだ場所から実機の手動採取設定を生成して起動する。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from icart_bringup.hardware_core import prepare_real, read_yaml, write_yaml, with_antenna_ground_height
from icart_bringup.gnss_config import resolve_selection
from icart_bringup.session_core import validate_domain
import os
from icart_bringup.record_paths import site_record_root, create_record_directory


def setup(context):
    selected = LaunchConfiguration('site').perform(context)
    sites = {'稲城': 'inagi', 'つくば': 'tsukuba'}
    if selected not in sites:
        raise ValueError('起動・設定で場所（稲城／つくば）を選択してください')
    validate_domain({}, 'real', int(os.environ.get('ROS_DOMAIN_ID', '0')))
    share = Path(get_package_share_directory('icart_bringup'))
    site, station = resolve_selection(read_yaml(share/'params/rtk_stations.yaml'), selected,
                                     LaunchConfiguration('station').perform(context))
    custom_path = context.launch_configurations.get('ntrip_config', '')
    custom = read_yaml(Path(custom_path).expanduser()) if station == 'custom' and custom_path else None
    root = LaunchConfiguration('output_root').perform(context).strip()
    root = site_record_root(selected) if not root or root == 'auto' else Path(root)
    output = None
    shares = [Path(get_package_share_directory(p)) for p in
              ['icart_bringup', 'route_planner', 'fast_lio', 'livox_ros_driver2']]
    mode = LaunchConfiguration('localization_mode').perform(context)
    if mode != 'gnss':
        raise ValueError('ログ記録では既存地図を照合しません。localization_mode=gnssを指定してください')
    settings = dict(localization_mode=mode)
    projection = None
    output = create_record_directory(root)
    hardware_path = None
    height = context.launch_configurations.get('master_height_ground_m', '').strip()
    if height:
        hardware = with_antenna_ground_height(read_yaml(share/'params/hardware.yaml'), float(height))
        hardware_path = output/'hardware.yaml'
        write_yaml(hardware_path, hardware)
    prepare_real(*shares, output / 'session', site, station=station, custom=custom, hardware=hardware_path,
                 survey_projection=projection)
    session_file = output/'session/session.yaml'
    write_yaml(session_file, dict(read_yaml(session_file), **settings))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(shares[0] / 'launch/survey.launch.py')),
        launch_arguments={'environment': 'real', 'session': str(output / 'session/session.yaml'),
                          'output': str(output / 'survey'), 'start_ui': 'false',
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
