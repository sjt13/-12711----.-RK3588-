from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = {
        'camera_name': 'camera',
        'camera_model': 'astra2',
        'config_file_path': '/opt/ros/humble/share/orbbec_camera/config/astra2.yaml',
        'uvc_backend': 'libuvc',
        'enable_color': True,
        'enable_depth': True,
        'enable_ir': True,
        'enable_point_cloud': True,
        'enable_colored_point_cloud': False,
        'color_width': 1280,
        'color_height': 720,
        'color_fps': 30,
        'color_format': 'MJPG',
        'depth_width': 800,
        'depth_height': 600,
        'depth_fps': 30,
        'depth_format': 'RLE',
        'depth_registration': False,
        'align_mode': 'HW',
        'ir_width': 800,
        'ir_height': 600,
        'ir_fps': 30,
        'ir_format': 'Y8',
        'publish_tf': True,
        'tf_publish_rate': 0.0,
        'enable_frame_sync': True,
    }

    return LaunchDescription([
        Node(
            package='orbbec_camera',
            executable='orbbec_camera_node',
            namespace='camera',
            name='camera',
            output='screen',
            parameters=[params],
        )
    ])
