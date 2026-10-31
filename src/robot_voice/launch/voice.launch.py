from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('announce_waypoints', default_value='false'),
        DeclareLaunchArgument('audio_device', default_value='default'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='robot_voice', executable='voice_node', name='robot_voice', output='screen',
             parameters=[{'announce_waypoints': ParameterValue(LaunchConfiguration('announce_waypoints'), value_type=bool),
                          'audio_device': ParameterValue(LaunchConfiguration('audio_device'), value_type=str),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
