from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description() -> LaunchDescription:
    share_dir = get_package_share_directory('uav_bringup')
    launch_dir = os.path.join(share_dir, 'launch')
    config_dir = os.path.join(share_dir, 'config')

    start_astra = LaunchConfiguration('start_astra')
    start_t265 = LaunchConfiguration('start_t265')
    start_lidar = LaunchConfiguration('start_lidar')
    start_lidar_safety = LaunchConfiguration('start_lidar_safety')
    start_depth_scan = LaunchConfiguration('start_depth_scan')
    start_slam_relay = LaunchConfiguration('start_slam_relay')
    start_rtabmap = LaunchConfiguration('start_rtabmap')
    start_fcu = LaunchConfiguration('start_fcu')
    publish_camera_static_tf = LaunchConfiguration('publish_camera_static_tf')
    publish_lidar_static_tf = LaunchConfiguration('publish_lidar_static_tf')

    rgb_topic = LaunchConfiguration('rgb_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    depth_scan_topic = LaunchConfiguration('depth_scan_topic')
    database_path = LaunchConfiguration('database_path')

    return LaunchDescription([
        DeclareLaunchArgument('start_astra', default_value='true'),
        DeclareLaunchArgument('start_t265', default_value='true'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('start_lidar_safety', default_value='true'),
        DeclareLaunchArgument('start_depth_scan', default_value='true'),
        DeclareLaunchArgument('start_slam_relay', default_value='true'),
        DeclareLaunchArgument('start_rtabmap', default_value='true'),
        DeclareLaunchArgument('start_fcu', default_value='false'),
        DeclareLaunchArgument('publish_camera_static_tf', default_value='true'),
        DeclareLaunchArgument('publish_lidar_static_tf', default_value='true'),
        DeclareLaunchArgument('delete_db_on_start', default_value='true'),

        DeclareLaunchArgument('rgb_topic', default_value='/uav/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/uav/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/uav/camera/color/camera_info'),
        DeclareLaunchArgument('odom_topic', default_value='/uav/odom'),
        DeclareLaunchArgument('scan_topic', default_value='/uav/lidar/scan'),
        DeclareLaunchArgument('depth_scan_topic', default_value='/uav/depth/scan'),
        DeclareLaunchArgument('database_path', default_value='/home/elf/ros2_ws/uav_autonomy_rtabmap.db'),
        DeclareLaunchArgument('slam_rgb_topic', default_value='/uav/slam/rgb/image_raw'),
        DeclareLaunchArgument('slam_depth_topic', default_value='/uav/slam/depth/image_raw'),
        DeclareLaunchArgument('slam_camera_info_topic', default_value='/uav/slam/rgb/camera_info'),
        DeclareLaunchArgument('slam_relay_publish_hz', default_value='5.0'),

        DeclareLaunchArgument('map_frame', default_value='uav_map'),
        DeclareLaunchArgument('odom_frame', default_value='uav/odom'),
        DeclareLaunchArgument('base_frame', default_value='uav/base_link'),
        DeclareLaunchArgument('camera_link_frame', default_value='uav/camera_link'),
        DeclareLaunchArgument('camera_optical_frame', default_value='uav/color_optical_frame'),
        DeclareLaunchArgument('lidar_frame', default_value='uav/lidar_link'),

        DeclareLaunchArgument('camera_x', default_value='0.030'),
        DeclareLaunchArgument('camera_y', default_value='0.000'),
        DeclareLaunchArgument('camera_z', default_value='-0.030'),
        DeclareLaunchArgument('camera_link_roll', default_value='0.0'),
        DeclareLaunchArgument('camera_link_pitch', default_value='0.47123889804'),
        DeclareLaunchArgument('camera_link_yaw', default_value='0.0'),
        DeclareLaunchArgument('camera_optical_roll', default_value='-2.04203522483'),
        DeclareLaunchArgument('camera_optical_pitch', default_value='0.0'),
        DeclareLaunchArgument('camera_optical_yaw', default_value='-1.57079632679'),

        DeclareLaunchArgument('lidar_x', default_value='0.000'),
        DeclareLaunchArgument('lidar_y', default_value='0.000'),
        DeclareLaunchArgument('lidar_z', default_value='0.000'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sensors_astra.launch.py')),
            condition=IfCondition(start_astra),
            launch_arguments={
                'enable_point_cloud': 'true',
                'enable_colored_point_cloud': 'true',
                'depth_registration': 'true',
                'publish_tf': 'false',
                'tf_publish_rate': '0.0',
                'color_width': '640',
                'color_height': '480',
                'color_fps': '30',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sensors_t265.launch.py')),
            condition=IfCondition(start_t265),
            launch_arguments={
                'publish_tf': 'false',
                'publish_rate_hz': '200.0',
                'start_bridge': 'true',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'uav_fcu_bringup.launch.py')),
            condition=IfCondition(start_fcu),
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='uav_camera_link_static_tf',
            condition=IfCondition(publish_camera_static_tf),
            arguments=[
                '--x', LaunchConfiguration('camera_x'),
                '--y', LaunchConfiguration('camera_y'),
                '--z', LaunchConfiguration('camera_z'),
                '--roll', LaunchConfiguration('camera_link_roll'),
                '--pitch', LaunchConfiguration('camera_link_pitch'),
                '--yaw', LaunchConfiguration('camera_link_yaw'),
                '--frame-id', LaunchConfiguration('base_frame'),
                '--child-frame-id', LaunchConfiguration('camera_link_frame'),
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='uav_camera_optical_static_tf',
            condition=IfCondition(publish_camera_static_tf),
            arguments=[
                '--x', LaunchConfiguration('camera_x'),
                '--y', LaunchConfiguration('camera_y'),
                '--z', LaunchConfiguration('camera_z'),
                '--roll', LaunchConfiguration('camera_optical_roll'),
                '--pitch', LaunchConfiguration('camera_optical_pitch'),
                '--yaw', LaunchConfiguration('camera_optical_yaw'),
                '--frame-id', LaunchConfiguration('base_frame'),
                '--child-frame-id', LaunchConfiguration('camera_optical_frame'),
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='uav_lidar_static_tf',
            condition=IfCondition(publish_lidar_static_tf),
            arguments=[
                '--x', LaunchConfiguration('lidar_x'),
                '--y', LaunchConfiguration('lidar_y'),
                '--z', LaunchConfiguration('lidar_z'),
                '--roll', LaunchConfiguration('lidar_roll'),
                '--pitch', LaunchConfiguration('lidar_pitch'),
                '--yaw', LaunchConfiguration('lidar_yaw'),
                '--frame-id', LaunchConfiguration('base_frame'),
                '--child-frame-id', LaunchConfiguration('lidar_frame'),
            ],
        ),

        Node(
            package='bluesea2',
            executable='bluesea2_node',
            name='uav_bluesea_lidar',
            output='screen',
            condition=IfCondition(start_lidar),
            parameters=[os.path.join(config_dir, 'uav_bluesea_uart.yaml')],
        ),
        Node(
            package='uav_autonomy_core',
            executable='lidar_safety_node',
            name='uav_lidar_safety_node',
            output='screen',
            condition=IfCondition(start_lidar_safety),
            parameters=[{
                'scan_topic': scan_topic,
                'front_sector_deg': 70.0,
                'side_sector_deg': 70.0,
                'stop_distance_m': 0.70,
                'slow_distance_m': 1.20,
                'scan_timeout_sec': 0.5,
                'publish_rate_hz': 5.0,
            }],
        ),
        Node(
            package='depthimage_to_laserscan',
            executable='depthimage_to_laserscan_node',
            name='uav_depthimage_to_laserscan',
            output='screen',
            condition=IfCondition(start_depth_scan),
            parameters=[{
                'output_frame': LaunchConfiguration('camera_optical_frame'),
                'range_min': 0.25,
                'range_max': 5.0,
                'scan_height': 8,
            }],
            remappings=[
                ('depth', depth_topic),
                ('depth_camera_info', camera_info_topic),
                ('scan', depth_scan_topic),
            ],
        ),
        Node(
            package='uav_autonomy_core',
            executable='slam_rgbd_relay_node',
            name='uav_slam_rgbd_relay_node',
            output='screen',
            condition=IfCondition(start_slam_relay),
            parameters=[{
                'color_image_in': rgb_topic,
                'depth_image_in': depth_topic,
                'color_info_in': camera_info_topic,
                'depth_info_in': '/uav/camera/depth/camera_info',
                'color_image_out': LaunchConfiguration('slam_rgb_topic'),
                'depth_image_out': LaunchConfiguration('slam_depth_topic'),
                'camera_info_out': LaunchConfiguration('slam_camera_info_topic'),
                'frame_id': LaunchConfiguration('camera_optical_frame'),
                'publish_hz': LaunchConfiguration('slam_relay_publish_hz'),
            }],
        ),
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='uav_rtabmap',
            namespace='uav_slam',
            output='screen',
            condition=IfCondition(start_rtabmap),
            parameters=[{
                'frame_id': LaunchConfiguration('base_frame'),
                'odom_frame_id': LaunchConfiguration('odom_frame'),
                'map_frame_id': LaunchConfiguration('map_frame'),
                'subscribe_rgb': True,
                'subscribe_depth': True,
                'subscribe_scan': False,
                'approx_sync': True,
                'queue_size': 30,
                'database_path': database_path,
                'delete_db_on_start': LaunchConfiguration('delete_db_on_start'),
                'Mem/IncrementalMemory': 'true',
                'Mem/InitWMWithAllNodes': 'false',
                'RGBD/OptimizeMaxError': '3.0',
                'Grid/FromDepth': 'true',
                'Grid/3D': 'true',
                'Grid/RangeMax': '5.0',
                'Grid/CellSize': '0.05',
                'Reg/Force3DoF': 'false',
            }],
            remappings=[
                ('rgb/image', LaunchConfiguration('slam_rgb_topic')),
                ('depth/image', LaunchConfiguration('slam_depth_topic')),
                ('rgb/camera_info', LaunchConfiguration('slam_camera_info_topic')),
                ('odom', odom_topic),
                ('scan', scan_topic),
                ('grid_map', '/uav/map'),
                ('grid_prob_map', '/uav/map'),
                ('cloud_map', '/uav/slam/cloud_map'),
                ('octomap_binary', '/uav/slam/octomap_binary'),
                ('octomap_full', '/uav/slam/octomap_full'),
            ],
        ),
    ])
