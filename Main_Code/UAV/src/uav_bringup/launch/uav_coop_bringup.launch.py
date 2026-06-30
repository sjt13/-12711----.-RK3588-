from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _run_preflight(context, *args, **kwargs):
    if not _as_bool(LaunchConfiguration('preflight').perform(context)):
        return []

    from uav_bringup.device_preflight import run_preflight

    preflight_args = [
        '--start-astra',
        LaunchConfiguration('start_astra').perform(context),
        '--start-t265',
        LaunchConfiguration('start_t265').perform(context),
        '--timeout-sec',
        LaunchConfiguration('preflight_timeout_sec').perform(context),
        '--min-usbfs-memory-mb',
        LaunchConfiguration('min_usbfs_memory_mb').perform(context),
        '--astra-depth-usb-path',
        LaunchConfiguration('astra_depth_usb_path').perform(context),
        '--astra-rgb-usb-path',
        LaunchConfiguration('astra_rgb_usb_path').perform(context),
        '--t265-ready-usb-path',
        LaunchConfiguration('t265_ready_usb_path').perform(context),
        '--t265-bootloader-usb-path',
        LaunchConfiguration('t265_bootloader_usb_path').perform(context),
        '--t265-ready-usb-ids',
        LaunchConfiguration('t265_ready_usb_ids').perform(context),
    ]
    try:
        messages = run_preflight(preflight_args)
    except Exception as exc:  # noqa: BLE001 - launch should show the device root cause.
        raise RuntimeError(
            f'uav_coop_bringup preflight failed; refusing to start partial graph: {exc}'
        ) from exc
    for message in messages:
        print(f'[preflight] {message}')
    return []


def generate_launch_description():
    uav_bringup_share = FindPackageShare('uav_bringup')
    coordination_share = FindPackageShare('coordination_manager')

    start_astra = LaunchConfiguration('start_astra')
    start_t265 = LaunchConfiguration('start_t265')
    start_yolo = LaunchConfiguration('start_yolo')
    start_coordination = LaunchConfiguration('start_coordination')
    start_rviz = LaunchConfiguration('start_rviz')
    start_robot_model = LaunchConfiguration('start_robot_model')
    publish_camera_static_tf = LaunchConfiguration('publish_camera_static_tf')
    publish_astra_link_static_tf = LaunchConfiguration('publish_astra_link_static_tf')
    preflight = LaunchConfiguration('preflight')

    return LaunchDescription([
        DeclareLaunchArgument('preflight', default_value='true'),
        DeclareLaunchArgument('preflight_timeout_sec', default_value='25.0'),
        DeclareLaunchArgument('min_usbfs_memory_mb', default_value='128'),
        DeclareLaunchArgument('astra_depth_usb_path', default_value='1-1.2.1'),
        DeclareLaunchArgument('astra_rgb_usb_path', default_value='1-1.2.2'),
        DeclareLaunchArgument('t265_ready_usb_path', default_value='1-1.4'),
        DeclareLaunchArgument('t265_bootloader_usb_path', default_value='1-1.4'),
        DeclareLaunchArgument('t265_ready_usb_ids', default_value='8087:0af3,8087:0b37'),
        DeclareLaunchArgument('start_astra', default_value='true'),
        DeclareLaunchArgument('start_t265', default_value='true'),
        DeclareLaunchArgument('start_yolo', default_value='true'),
        DeclareLaunchArgument('start_coordination', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('start_robot_model', default_value='true'),
        DeclareLaunchArgument('publish_rviz_status_markers', default_value='false'),
        DeclareLaunchArgument('astra_color_width', default_value='640'),
        DeclareLaunchArgument('astra_color_height', default_value='480'),
        DeclareLaunchArgument('astra_color_fps', default_value='30'),
        DeclareLaunchArgument('astra_color_format', default_value='RGB'),
        DeclareLaunchArgument('astra_enable_color_auto_exposure', default_value='true'),
        DeclareLaunchArgument('astra_color_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('astra_color_camera_info_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('astra_depth_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('astra_depth_camera_info_qos', default_value='SENSOR_DATA'),
        DeclareLaunchArgument('astra_enable_point_cloud', default_value='false'),
        DeclareLaunchArgument('astra_enable_colored_point_cloud', default_value='false'),
        DeclareLaunchArgument('astra_depth_registration', default_value='true'),
        DeclareLaunchArgument('publish_camera_static_tf', default_value='true'),
        DeclareLaunchArgument('publish_astra_link_static_tf', default_value='true'),
        DeclareLaunchArgument('manual_alignment_valid', default_value='true'),
        DeclareLaunchArgument('require_map', default_value='false'),
        DeclareLaunchArgument('map_to_uav_odom_x', default_value='0.0'),
        DeclareLaunchArgument('map_to_uav_odom_y', default_value='0.0'),
        DeclareLaunchArgument('map_to_uav_odom_z', default_value='0.0'),
        DeclareLaunchArgument('map_to_uav_odom_yaw', default_value='0.0'),
        DeclareLaunchArgument('camera_frame_id', default_value='uav/color_optical_frame'),
        DeclareLaunchArgument('camera_parent_frame', default_value='uav/base_link'),
        DeclareLaunchArgument('camera_tf_x', default_value='0.0'),
        DeclareLaunchArgument('camera_tf_y', default_value='0.0'),
        DeclareLaunchArgument('camera_tf_z', default_value='0.0'),
        DeclareLaunchArgument('camera_tf_roll', default_value='0.0'),
        DeclareLaunchArgument('camera_tf_pitch', default_value='0.0'),
        DeclareLaunchArgument('camera_tf_yaw', default_value='0.0'),
        DeclareLaunchArgument('astra_link_frame', default_value='uav/camera_link'),
        DeclareLaunchArgument('astra_link_parent_frame', default_value='uav/base_link'),
        DeclareLaunchArgument('astra_link_tf_x', default_value='0.0'),
        DeclareLaunchArgument('astra_link_tf_y', default_value='0.0'),
        DeclareLaunchArgument('astra_link_tf_z', default_value='0.0'),
        DeclareLaunchArgument('astra_link_tf_roll', default_value='0.0'),
        DeclareLaunchArgument('astra_link_tf_pitch', default_value='0.0'),
        DeclareLaunchArgument('astra_link_tf_yaw', default_value='0.0'),
        DeclareLaunchArgument('depth_topic', default_value='/uav/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/uav/camera/depth/camera_info'),
        DeclareLaunchArgument('yolo_model_path', default_value='/home/elf/rknn/yolo11n_indoor_uav/model/yolo11n_indoor_uav_i8_calib.rknn'),
        DeclareLaunchArgument('yolo_img_width', default_value='640'),
        DeclareLaunchArgument('yolo_img_height', default_value='640'),
        DeclareLaunchArgument('yolo_class_names_path', default_value='/home/elf/rknn/yolo11n_indoor_uav/model/classes.txt'),
        DeclareLaunchArgument('yolo_image_topic', default_value='/uav/camera/color/image_raw'),
        DeclareLaunchArgument('yolo_timer_hz', default_value='30.0'),
        DeclareLaunchArgument('yolo_npu_core_mask', default_value='7'),
        DeclareLaunchArgument('yolo_rknn_backend', default_value='lite'),
        DeclareLaunchArgument('yolo_object_threshold', default_value='0.55'),
        DeclareLaunchArgument('yolo_nms_threshold', default_value='0.45'),
        DeclareLaunchArgument('yolo_annotated_publish_hz', default_value='30.0'),
        DeclareLaunchArgument('yolo_publish_annotated_image', default_value='true'),
        DeclareLaunchArgument('yolo_draw_fps_overlay', default_value='true'),
        DeclareLaunchArgument('yolo_cpp_annotator', default_value='true'),
        DeclareLaunchArgument('rviz_marker_publish_rate_hz', default_value='20.0'),
        DeclareLaunchArgument('rviz_marker_include_pose_markers', default_value='false'),
        DeclareLaunchArgument('rviz_marker_publish_status_text', default_value='false'),
        DeclareLaunchArgument('rviz_marker_publish_target_info_text', default_value='true'),
        DeclareLaunchArgument('rviz_marker_cleanup_legacy_markers', default_value='true'),
        DeclareLaunchArgument('target_min_score', default_value='0.55'),
        DeclareLaunchArgument('target_allowed_classes', default_value='all'),
        DeclareLaunchArgument('target_min_z_m', default_value='-3.0'),
        DeclareLaunchArgument('target_max_z_m', default_value='3.0'),
        DeclareLaunchArgument('multi_target_new_target_confirm_count', default_value='1'),
        DeclareLaunchArgument('target_projection_max_rate_hz', default_value='5.0'),
        DeclareLaunchArgument('t265_publish_rate_hz', default_value='30.0'),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([
            coordination_share,
            'rviz',
            'uav_shared_map_detailed.rviz',
        ])),
        OpaqueFunction(function=_run_preflight),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([uav_bringup_share, 'launch', 'sensors_astra.launch.py'])
            ),
            condition=IfCondition(start_astra),
            launch_arguments={
                'serial_number': 'ACRF3530049',
                'product_id': '0x060f',
                'connection_delay': '1000',
                'camera_name': 'uav_camera',
                'enable_point_cloud': LaunchConfiguration('astra_enable_point_cloud'),
                'enable_colored_point_cloud': LaunchConfiguration('astra_enable_colored_point_cloud'),
                'depth_registration': LaunchConfiguration('astra_depth_registration'),
                'color_width': LaunchConfiguration('astra_color_width'),
                'color_height': LaunchConfiguration('astra_color_height'),
                'color_fps': LaunchConfiguration('astra_color_fps'),
                'color_format': LaunchConfiguration('astra_color_format'),
                'enable_color_auto_exposure': LaunchConfiguration('astra_enable_color_auto_exposure'),
                'color_qos': LaunchConfiguration('astra_color_qos'),
                'color_camera_info_qos': LaunchConfiguration('astra_color_camera_info_qos'),
                'depth_qos': LaunchConfiguration('astra_depth_qos'),
                'depth_camera_info_qos': LaunchConfiguration('astra_depth_camera_info_qos'),
                'publish_tf': 'false',
                'tf_publish_rate': '0.0',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([uav_bringup_share, 'launch', 'sensors_t265.launch.py'])
            ),
            condition=IfCondition(start_t265),
            launch_arguments={
                'publish_tf': 'false',
                'start_bridge': 'true',
                'publish_rate_hz': LaunchConfiguration('t265_publish_rate_hz'),
            }.items(),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='uav_camera_static_tf',
            output='screen',
            condition=IfCondition(publish_camera_static_tf),
            arguments=[
                '--x', LaunchConfiguration('camera_tf_x'),
                '--y', LaunchConfiguration('camera_tf_y'),
                '--z', LaunchConfiguration('camera_tf_z'),
                '--roll', LaunchConfiguration('camera_tf_roll'),
                '--pitch', LaunchConfiguration('camera_tf_pitch'),
                '--yaw', LaunchConfiguration('camera_tf_yaw'),
                '--frame-id', LaunchConfiguration('camera_parent_frame'),
                '--child-frame-id', LaunchConfiguration('camera_frame_id'),
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='uav_astra_link_static_tf',
            output='screen',
            condition=IfCondition(publish_astra_link_static_tf),
            arguments=[
                '--x', LaunchConfiguration('astra_link_tf_x'),
                '--y', LaunchConfiguration('astra_link_tf_y'),
                '--z', LaunchConfiguration('astra_link_tf_z'),
                '--roll', LaunchConfiguration('astra_link_tf_roll'),
                '--pitch', LaunchConfiguration('astra_link_tf_pitch'),
                '--yaw', LaunchConfiguration('astra_link_tf_yaw'),
                '--frame-id', LaunchConfiguration('astra_link_parent_frame'),
                '--child-frame-id', LaunchConfiguration('astra_link_frame'),
            ],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='uav_robot_state_publisher',
            output='screen',
            condition=IfCondition(start_robot_model),
            remappings=[
                ('/robot_description', '/uav/robot_description'),
                ('/joint_states', '/uav/joint_states'),
            ],
            parameters=[{
                'robot_description': ParameterValue(
                    Command([
                        'cat ',
                        PathJoinSubstitution([uav_bringup_share, 'urdf', 'p450_uav.urdf']),
                    ]),
                    value_type=str,
                ),
                'publish_frequency': 20.0,
                'frame_prefix': '',
            }],
        ),
        Node(
            package='car_yolo',
            executable='yolo_detector_node',
            prefix='taskset -c 6,7',
            additional_env={
                'LD_LIBRARY_PATH': [
                    '/home/elf/rknn/rknn-toolkit2-2.3.0/rknpu2/runtime/Linux/librknn_api/aarch64:',
                    EnvironmentVariable('LD_LIBRARY_PATH', default_value=''),
                ],
            },
            name='uav_yolo_detector_node',
            output='screen',
            condition=IfCondition(start_yolo),
            parameters=[{
                'model_path': LaunchConfiguration('yolo_model_path'),
                'img_width': LaunchConfiguration('yolo_img_width'),
                'img_height': LaunchConfiguration('yolo_img_height'),
                'class_names_path': LaunchConfiguration('yolo_class_names_path'),
                'input_mode': 'topic',
                'image_topic': LaunchConfiguration('yolo_image_topic'),
                'camera_frame_id': LaunchConfiguration('camera_frame_id'),
                'use_image_header_frame_id': False,
                'detections_topic': '/uav/yolo/detections',
                'annotated_image_topic': '/uav/yolo/image_annotated',
                'publish_fps_topic': '/uav/yolo/debug_fps',
                'timer_hz': LaunchConfiguration('yolo_timer_hz'),
                'npu_core_mask': LaunchConfiguration('yolo_npu_core_mask'),
                'rknn_backend': LaunchConfiguration('yolo_rknn_backend'),
                'object_threshold': LaunchConfiguration('yolo_object_threshold'),
                'obj_thresh': LaunchConfiguration('yolo_object_threshold'),
                'nms_threshold': LaunchConfiguration('yolo_nms_threshold'),
                'annotated_publish_hz': LaunchConfiguration('yolo_annotated_publish_hz'),
                'publish_annotated_image': False,
                'draw_fps_overlay': LaunchConfiguration('yolo_draw_fps_overlay'),
            }],
        ),
        Node(
            package='yolo_annotator_cpp',
            executable='yolo_annotator_node',
            name='uav_yolo_annotator_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('yolo_publish_annotated_image')),
            parameters=[{
                'image_topic': LaunchConfiguration('yolo_image_topic'),
                'detections_topic': '/uav/yolo/detections',
                'annotated_topic': '/uav/yolo/image_annotated',
                'compressed_topic': '/uav/yolo/image_annotated/compressed',
                'output_frame_id': LaunchConfiguration('camera_frame_id'),
                'publish_hz': LaunchConfiguration('yolo_annotated_publish_hz'),
                'publish_raw': False,
                'draw_fps': LaunchConfiguration('yolo_draw_fps_overlay'),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    coordination_share,
                    'launch',
                    'uav_rgbd_target_pipeline.launch.py',
                ])
            ),
            condition=IfCondition(start_coordination),
            launch_arguments={
                'manual_alignment_valid': LaunchConfiguration('manual_alignment_valid'),
                'require_map': LaunchConfiguration('require_map'),
                'require_uav_target_frame': 'false',
                'map_to_uav_odom_x': LaunchConfiguration('map_to_uav_odom_x'),
                'map_to_uav_odom_y': LaunchConfiguration('map_to_uav_odom_y'),
                'map_to_uav_odom_z': LaunchConfiguration('map_to_uav_odom_z'),
                'map_to_uav_odom_yaw': LaunchConfiguration('map_to_uav_odom_yaw'),
                'camera_frame_id': LaunchConfiguration('camera_frame_id'),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                'min_score': LaunchConfiguration('target_min_score'),
                'allowed_classes': LaunchConfiguration('target_allowed_classes'),
                'target_min_z_m': LaunchConfiguration('target_min_z_m'),
                'target_max_z_m': LaunchConfiguration('target_max_z_m'),
                'multi_target_new_target_confirm_count': LaunchConfiguration(
                    'multi_target_new_target_confirm_count'
                ),
                'projection_max_rate_hz': LaunchConfiguration('target_projection_max_rate_hz'),
                'publish_rviz_status_markers': LaunchConfiguration('publish_rviz_status_markers'),
                'rviz_marker_publish_rate_hz': LaunchConfiguration('rviz_marker_publish_rate_hz'),
                'rviz_marker_include_pose_markers': LaunchConfiguration('rviz_marker_include_pose_markers'),
                'rviz_marker_publish_status_text': LaunchConfiguration('rviz_marker_publish_status_text'),
                'rviz_marker_publish_target_info_text': LaunchConfiguration('rviz_marker_publish_target_info_text'),
                'rviz_marker_cleanup_legacy_markers': LaunchConfiguration('rviz_marker_cleanup_legacy_markers'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    coordination_share,
                    'launch',
                    'shared_map_rviz.launch.py',
                ])
            ),
            condition=IfCondition(start_rviz),
            launch_arguments={
                'rviz_config': LaunchConfiguration('rviz_config'),
            }.items(),
        ),
    ])
