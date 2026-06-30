from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package='uav_state_node',
            executable='state_node',
            name='uav_state_node',
            output='screen',
        ),
        Node(
            package='uav_state_node',
            executable='t265_odom_bridge_node',
            name='t265_odom_bridge_node',
            output='screen',
            parameters=[{
                'input_topic': '/camera/odom/sample',
                'output_topic': '/uav/odom',
                'output_frame_id': 'uav/odom',
                'output_child_frame_id': 'uav/base_link',
                'preserve_input_frames': False,
            }],
        ),
        Node(
            package='uav_action_node',
            executable='action_node',
            name='uav_action_node',
            output='screen',
        ),
    ])
