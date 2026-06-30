from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import SetRemap


SOURCE_ORBBEC_PREFIXES = [
    '/home/elf/orbbec_ws/install/orbbec_description',
    '/home/elf/orbbec_ws/install/orbbec_camera',
    '/home/elf/orbbec_ws/install/orbbec_camera_msgs',
]
SOURCE_ORBBEC_PREFIX_PATH = ':'.join(SOURCE_ORBBEC_PREFIXES)
SOURCE_ORBBEC_LIBRARY_PATH = (
    '/home/elf/orbbec_ws/install/orbbec_camera/lib:'
    '/home/elf/orbbec_ws/install/orbbec_camera_msgs/lib'
)
SOURCE_ORBBEC_PYTHONPATH = (
    '/home/elf/orbbec_ws/install/orbbec_camera_msgs/local/lib/python3.10/dist-packages'
)
SOURCE_ORBBEC_LAUNCH = (
    '/home/elf/orbbec_ws/install/orbbec_camera/share/orbbec_camera/launch/astra_pro_plus.launch.xml'
)


def generate_launch_description():
    camera_name = LaunchConfiguration('camera_name')
    serial_number = LaunchConfiguration('serial_number')
    product_id = LaunchConfiguration('product_id')
    enable_point_cloud = LaunchConfiguration('enable_point_cloud')
    enable_colored_point_cloud = LaunchConfiguration('enable_colored_point_cloud')
    depth_registration = LaunchConfiguration('depth_registration')
    connection_delay = LaunchConfiguration('connection_delay')
    color_width = LaunchConfiguration('color_width')
    color_height = LaunchConfiguration('color_height')
    color_fps = LaunchConfiguration('color_fps')
    color_format = LaunchConfiguration('color_format')
    enable_color_auto_exposure = LaunchConfiguration('enable_color_auto_exposure')
    color_qos = LaunchConfiguration('color_qos')
    color_camera_info_qos = LaunchConfiguration('color_camera_info_qos')
    depth_qos = LaunchConfiguration('depth_qos')
    depth_camera_info_qos = LaunchConfiguration('depth_camera_info_qos')
    publish_tf = LaunchConfiguration('publish_tf')
    tf_publish_rate = LaunchConfiguration('tf_publish_rate')

    return LaunchDescription([
        SetEnvironmentVariable(
            'AMENT_PREFIX_PATH',
            [
                SOURCE_ORBBEC_PREFIX_PATH,
                ':',
                EnvironmentVariable('AMENT_PREFIX_PATH', default_value=''),
            ],
        ),
        SetEnvironmentVariable(
            'CMAKE_PREFIX_PATH',
            [
                SOURCE_ORBBEC_PREFIX_PATH,
                ':',
                EnvironmentVariable('CMAKE_PREFIX_PATH', default_value=''),
            ],
        ),
        SetEnvironmentVariable(
            'LD_LIBRARY_PATH',
            [
                SOURCE_ORBBEC_LIBRARY_PATH,
                ':',
                EnvironmentVariable('LD_LIBRARY_PATH', default_value=''),
            ],
        ),
        SetEnvironmentVariable(
            'PATH',
            ['/opt/ros/humble/bin:', EnvironmentVariable('PATH', default_value='')],
        ),
        SetEnvironmentVariable(
            'PYTHONPATH',
            [
                SOURCE_ORBBEC_PYTHONPATH,
                ':',
                '/opt/ros/humble/lib/python3.10/site-packages:',
                '/opt/ros/humble/local/lib/python3.10/dist-packages:',
                EnvironmentVariable('PYTHONPATH', default_value=''),
            ],
        ),
        DeclareLaunchArgument('camera_name', default_value='uav_camera'),
        DeclareLaunchArgument('serial_number', default_value=''),
        DeclareLaunchArgument('product_id', default_value=''),
        DeclareLaunchArgument('enable_point_cloud', default_value='true'),
        DeclareLaunchArgument('enable_colored_point_cloud', default_value='false'),
        DeclareLaunchArgument('depth_registration', default_value='true'),
        DeclareLaunchArgument('connection_delay', default_value='1000'),
        DeclareLaunchArgument('color_width', default_value='640'),
        DeclareLaunchArgument('color_height', default_value='480'),
        DeclareLaunchArgument('color_fps', default_value='30'),
        DeclareLaunchArgument('color_format', default_value='RGB'),
        DeclareLaunchArgument('enable_color_auto_exposure', default_value='false'),
        DeclareLaunchArgument('color_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('color_camera_info_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('depth_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('depth_camera_info_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('publish_tf', default_value='false'),
        DeclareLaunchArgument('tf_publish_rate', default_value='0.0'),
        SetRemap(src='/camera/color/image_raw', dst='/uav/camera/color/image_raw'),
        SetRemap(src='/camera/color/camera_info', dst='/uav/camera/color/camera_info'),
        SetRemap(src='/camera/depth/image_raw', dst='/uav/camera/depth/image_raw'),
        SetRemap(src='/camera/depth/camera_info', dst='/uav/camera/depth/camera_info'),
        SetRemap(src='/camera/depth/color/points', dst='/uav/camera/depth_registered/points'),
        SetRemap(src='/camera/depth_registered/points', dst='/uav/camera/depth_registered/points'),
        SetRemap(src='/camera/odom/sample', dst='/uav/camera/odom/sample'),
        SetRemap(src='/camera/pose/sample', dst='/uav/camera/pose/sample'),
        SetRemap(src='/uav_camera/color/image_raw', dst='/uav/camera/color/image_raw'),
        SetRemap(src='/uav_camera/color/camera_info', dst='/uav/camera/color/camera_info'),
        SetRemap(src='/uav_camera/depth/image_raw', dst='/uav/camera/depth/image_raw'),
        SetRemap(src='/uav_camera/depth/camera_info', dst='/uav/camera/depth/camera_info'),
        SetRemap(src='/uav_camera/depth/color/points', dst='/uav/camera/depth_registered/points'),
        SetRemap(src='/uav_camera/depth_registered/points', dst='/uav/camera/depth_registered/points'),
        SetRemap(src='/uav_camera/odom/sample', dst='/uav/camera/odom/sample'),
        SetRemap(src='/uav_camera/pose/sample', dst='/uav/camera/pose/sample'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(SOURCE_ORBBEC_LAUNCH),
            launch_arguments={
                'camera_name': camera_name,
                'serial_number': serial_number,
                'product_id': product_id,
                'enable_point_cloud': enable_point_cloud,
                'enable_colored_point_cloud': enable_colored_point_cloud,
                'depth_registration': depth_registration,
                'connection_delay': connection_delay,
                'color_width': color_width,
                'color_height': color_height,
                'color_fps': color_fps,
                'color_format': color_format,
                'enable_color_auto_exposure': enable_color_auto_exposure,
                'color_qos': color_qos,
                'color_camera_info_qos': color_camera_info_qos,
                'depth_qos': depth_qos,
                'depth_camera_info_qos': depth_camera_info_qos,
                'publish_tf': publish_tf,
                'tf_publish_rate': tf_publish_rate,
                'enable_ir': 'false',
                'enable_color': 'true',
                'enable_depth': 'true',
            }.items(),
        ),
    ])
