from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    video_device = LaunchConfiguration('video_device')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    pixel_format = LaunchConfiguration('pixel_format')

    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video21'),
        DeclareLaunchArgument('image_width', default_value='1920'),
        DeclareLaunchArgument('image_height', default_value='1080'),
        DeclareLaunchArgument('pixel_format', default_value='mjpeg2rgb'),
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_rgb_camera',
            output='screen',
            parameters=[{
                'video_device': video_device,
                'image_width': image_width,
                'image_height': image_height,
                'pixel_format': pixel_format,
                'camera_frame_id': 'usb_rgb_camera_link',
            }],
        ),
    ])
