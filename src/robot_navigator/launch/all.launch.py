"""navigator・シミュレータ・速度指令muxの起動設定。

走行許可にはfollower_stateとactive_routeが必要。
active_target_topicは表示側と既存コマンドの互換引数で、navigatorの制御入力には使わない。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = FindPackageShare('robot_navigator')
    drive_mode_share = FindPackageShare('drive_mode_manager')
    default_param = PathJoinSubstitution([pkg_share, 'params', 'default.yaml'])
    navigator_launch = PathJoinSubstitution([pkg_share, 'launch', 'robot_navigator.launch.py'])
    drive_mode_launch = PathJoinSubstitution([
        drive_mode_share,
        'launch',
        'drive_mode_manager.launch.py',
    ])

    param_file_arg = DeclareLaunchArgument(
        'param_file',
        default_value=default_param,
        description='robot_navigator ノードの既定パラメータファイル',
    )
    node_name_arg = DeclareLaunchArgument(
        'node_name', default_value='robot_navigator', description='robot_navigator のノード名'
    )
    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic', default_value='/scan', description='LaserScan 入力トピック'
    )
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/ypspur_ros/odom',
        description='オドメトリ入力トピック',
    )
    pose_enu_topic_arg = DeclareLaunchArgument(
        'pose_enu_topic', default_value='/localization/pose_enu', description='ENU自己位置入力トピック'
    )
    active_target_topic_arg = DeclareLaunchArgument(
        'active_target_topic',
        default_value='/active_target',
        description='表示・既存コマンド互換用。navigatorの制御入力には使わない',
    )
    follower_state_topic_arg = DeclareLaunchArgument(
        'follower_state_topic',
        default_value='/follower_state',
        description='状態・経路世代・走行目標の入力トピック',
    )
    active_route_topic_arg = DeclareLaunchArgument(
        'active_route_topic',
        default_value='/active_route',
        description='走行目標の経路世代を確認するルート入力トピック',
    )
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value='/cmd_vel/autonomous',
        description='robot_navigator の Twist 出力トピック',
    )
    use_drive_mode_manager_arg = DeclareLaunchArgument(
        'use_drive_mode_manager',
        default_value='true',
        description='drive_mode_manager の mux を併用する',
    )
    marker_topic_arg = DeclareLaunchArgument(
        'marker_topic',
        default_value='/direction_marker',
        description='可視化 Marker 出力トピック',
    )
    obstacle_hint_topic_arg = DeclareLaunchArgument(
        'obstacle_hint_topic',
        default_value='/obstacle_avoidance_hint',
        description='障害物ヒント入力トピック',
    )

    param_file = LaunchConfiguration('param_file')
    node_name = LaunchConfiguration('node_name')
    scan_topic = LaunchConfiguration('scan_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    pose_enu_topic = LaunchConfiguration('pose_enu_topic')
    active_target_topic = LaunchConfiguration('active_target_topic')
    follower_state_topic = LaunchConfiguration('follower_state_topic')
    active_route_topic = LaunchConfiguration('active_route_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    marker_topic = LaunchConfiguration('marker_topic')
    obstacle_hint_topic = LaunchConfiguration('obstacle_hint_topic')
    use_drive_mode_manager = LaunchConfiguration('use_drive_mode_manager')

    drive_mode_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(drive_mode_launch),
        launch_arguments={
            'start_gui': 'false',
        }.items(),
        condition=IfCondition(use_drive_mode_manager),
    )

    navigator_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigator_launch),
        launch_arguments={
            'param_file': param_file,
            'require_motion_limits': 'false',
            'node_name': node_name,
            'scan_topic': scan_topic,
            'odom_topic': odom_topic,
            'pose_enu_topic': pose_enu_topic,
            'active_target_topic': active_target_topic,
            'follower_state_topic': follower_state_topic,
            'active_route_topic': active_route_topic,
            'cmd_vel_topic': cmd_vel_topic,
            'marker_topic': marker_topic,
            'obstacle_hint_topic': obstacle_hint_topic,
        }.items(),
    )

    simulator_node = Node(
        package='robot_navigator',
        executable='robot_simulator',
        name='robot_simulator',
        output='screen',
        parameters=[
            {
                'cycle_hz': 10.0,
                'publish_tf': True,
                'pose_noise_std_m': 0.0,
                'yaw_noise_std_deg': 0.0,
                'pose_topic': pose_enu_topic,
                'enable_glitch_trigger': True,
                'glitch_trigger_topic': '/localization/pose_enu_glitch_trigger',
                'glitch_cooldown_sec': 5.0,
                'glitch_wait_after_stop_sec': 5.0,
                'glitch_radius_min_m': 2.0,
                'glitch_radius_max_m': 3.0,
                'glitch_yaw_min_deg': 60.0,
                'glitch_yaw_max_deg': 90.0,
                'glitch_cov_floor_m2': 0.25,
                'glitch_yaw_cov_floor_deg2': 25.0,
                'glitch_linear_stop_threshold': 0.02,
                'glitch_angular_stop_threshold': 0.02,
            }
        ],
        remappings=[
            ('/odom', odom_topic),
        ],
    )

    return LaunchDescription(
        [
            param_file_arg,
            node_name_arg,
            scan_topic_arg,
            odom_topic_arg,
            pose_enu_topic_arg,
            active_target_topic_arg,
            follower_state_topic_arg,
            active_route_topic_arg,
            cmd_vel_topic_arg,
            use_drive_mode_manager_arg,
            marker_topic_arg,
            obstacle_hint_topic_arg,
            drive_mode_include,
            navigator_include,
            simulator_node,
        ]
    )
