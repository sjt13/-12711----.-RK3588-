from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='coordination_manager', executable='global_alignment_node', output='screen'),
        Node(package='coordination_manager', executable='target_projection_node', output='screen'),
        Node(package='coordination_manager', executable='target_manager_node', output='screen'),
    ])
