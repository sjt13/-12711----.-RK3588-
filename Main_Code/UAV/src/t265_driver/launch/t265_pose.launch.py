from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('publish_rate_hz', default_value='200.0'),
        Node(
            package='t265_driver',
            executable='t265_pose_node',
            name='t265_pose_node',
            output='screen',
            parameters=[{
                'serial_no': LaunchConfiguration('serial_no'),
                'odom_topic': '/camera/odom/sample',
                'pose_topic': '/camera/pose/sample',
                'frame_id': 'camera_odom_frame',
                'child_frame_id': 'camera_pose_frame',
                'publish_tf': LaunchConfiguration('publish_tf'),
                'publish_rate_hz': LaunchConfiguration('publish_rate_hz'),
            }],
        ),
    ])
