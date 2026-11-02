"""状態・経路世代・目標をfollower_stateから受けるnavigatorの起動設定。

active_target_topicは表示側と既存コマンドの互換引数で、navigatorの制御入力には使わない。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = FindPackageShare('robot_navigator')
    default_param = PathJoinSubstitution([pkg_share, 'params', 'default.yaml'])

    param_file_arg = DeclareLaunchArgument(
        'param_file',
        default_value=default_param,
        description='robot_navigator ノードの既定パラメータファイル',
    )
    node_name_arg = DeclareLaunchArgument(
        'node_name', default_value='robot_navigator', description='ノード名'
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
        'cmd_vel_topic', default_value='/cmd_vel', description='Twist 出力トピック'
    )
    marker_topic_arg = DeclareLaunchArgument(
        'marker_topic',
        default_value='/direction_marker',
        description='可視化 cmd_vel_topicMarker 出力トピック',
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

    navigator_node = Node(
        package='robot_navigator',
        executable='robot_navigator',
        name=node_name,
        output='screen',
        emulate_tty=True,
        parameters=[param_file, {'require_motion_limits': ParameterValue(
            LaunchConfiguration('require_motion_limits'), value_type=bool)}],
        remappings=[
            ('scan', scan_topic),
            ('odom', odom_topic),
            ('localization/pose_enu', pose_enu_topic),
            ('active_target', active_target_topic),
            ('follower_state', follower_state_topic),
            ('active_route', active_route_topic),
            ('cmd_vel', cmd_vel_topic),
            ('direction_marker', marker_topic),
            ('obstacle_avoidance_hint', obstacle_hint_topic),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('require_motion_limits', default_value='true',
                                  description='実機ではtrue。シミュレータのみfalse'),
            param_file_arg,
            node_name_arg,
            scan_topic_arg,
            odom_topic_arg,
            pose_enu_topic_arg,
            active_target_topic_arg,
            follower_state_topic_arg,
            active_route_topic_arg,
            cmd_vel_topic_arg,
            marker_topic_arg,
            obstacle_hint_topic_arg,
            navigator_node,
        ]
    )
