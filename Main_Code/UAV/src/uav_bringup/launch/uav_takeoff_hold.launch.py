from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('confirm_fly', default_value='false'),
        DeclareLaunchArgument('target_altitude_m', default_value='1.0'),
        DeclareLaunchArgument('publish_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('prestream_sec', default_value='3.0'),
        DeclareLaunchArgument('takeoff_timeout_sec', default_value='30.0'),
        DeclareLaunchArgument('position_tolerance_m', default_value='0.20'),
        Node(
            package='uav_mission_executor',
            executable='takeoff_hold_node',
            name='uav_takeoff_hold_node',
            output='screen',
            parameters=[{
                'confirm_fly': LaunchConfiguration('confirm_fly'),
                'target_altitude_m': LaunchConfiguration('target_altitude_m'),
                'publish_rate_hz': LaunchConfiguration('publish_rate_hz'),
                'prestream_sec': LaunchConfiguration('prestream_sec'),
                'takeoff_timeout_sec': LaunchConfiguration('takeoff_timeout_sec'),
                'position_tolerance_m': LaunchConfiguration('position_tolerance_m'),
            }],
        ),
    ])
