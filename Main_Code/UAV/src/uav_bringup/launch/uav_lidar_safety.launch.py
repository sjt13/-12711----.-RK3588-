from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('scan_topic', default_value='/uav/lidar/scan'),
        DeclareLaunchArgument('front_sector_deg', default_value='70.0'),
        DeclareLaunchArgument('side_sector_deg', default_value='70.0'),
        DeclareLaunchArgument('stop_distance_m', default_value='0.70'),
        DeclareLaunchArgument('slow_distance_m', default_value='1.20'),
        DeclareLaunchArgument('scan_timeout_sec', default_value='0.5'),
        Node(
            package='uav_autonomy_core',
            executable='lidar_safety_node',
            name='lidar_safety_node',
            output='screen',
            parameters=[{
                'scan_topic': LaunchConfiguration('scan_topic'),
                'front_sector_deg': LaunchConfiguration('front_sector_deg'),
                'side_sector_deg': LaunchConfiguration('side_sector_deg'),
                'stop_distance_m': LaunchConfiguration('stop_distance_m'),
                'slow_distance_m': LaunchConfiguration('slow_distance_m'),
                'scan_timeout_sec': LaunchConfiguration('scan_timeout_sec'),
            }],
        ),
    ])
