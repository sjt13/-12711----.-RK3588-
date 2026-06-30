from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    start_bridge = LaunchConfiguration('start_bridge')
    return LaunchDescription([
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('publish_rate_hz', default_value='200.0'),
        DeclareLaunchArgument('start_bridge', default_value='true'),
        Node(
            package='t265_driver',
            executable='t265_pose_node',
            name='uav_t265_pose_node',
            output='screen',
            parameters=[{
                'serial_no': LaunchConfiguration('serial_no'),
                'odom_topic': '/uav/t265/odom/sample',
                'pose_topic': '/uav/t265/pose/sample',
                'frame_id': 'uav/t265_odom_frame',
                'child_frame_id': 'uav/t265_pose_frame',
                'publish_tf': LaunchConfiguration('publish_tf'),
                'publish_rate_hz': LaunchConfiguration('publish_rate_hz'),
            }],
        ),
        Node(
            package='uav_state_node',
            executable='t265_odom_bridge_node',
            name='uav_t265_odom_bridge_node',
            output='screen',
            condition=IfCondition(start_bridge),
            parameters=[{
                'input_topic': '/uav/t265/odom/sample',
                'output_topic': '/uav/odom',
                'output_frame_id': 'uav/odom',
                'output_child_frame_id': 'uav/base_link',
                'preserve_input_frames': False,
                'convert_realsense_to_ros_frame': True,
            }],
        ),
    ])
