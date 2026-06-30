from pathlib import Path


def test_sensor_launch_and_config_files_exist():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    assert (root / 'launch' / 'sensors_t265.launch.py').exists()
    assert (root / 'launch' / 'sensors_astra.launch.py').exists()
    assert (root / 'launch' / 'sensors_usb_rgb.launch.py').exists()
    assert (root / 'launch' / 'uav_sensors_bringup.launch.py').exists()
    assert (root / 'launch' / 'uav_coop_bringup.launch.py').exists()
    assert (root / 'rviz' / 'uav_sensors_bringup.rviz').exists()
    assert (root / 'config' / 'manual_anchor.yaml').exists()
    assert (root / 'config' / 'uav_coop_tf.env').exists()
    assert (root / 'scripts' / 'uav_coop_start.sh').exists()
    assert (root / 'scripts' / 'uav_coop_stop.sh').exists()


def test_sensor_files_contain_required_keywords():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    combined = (root / 'launch' / 'uav_sensors_bringup.launch.py').read_text()
    rviz_text = (root / 'rviz' / 'uav_sensors_bringup.rviz').read_text()
    anchor_text = (root / 'config' / 'manual_anchor.yaml').read_text()

    assert 'sensors_t265.launch.py' in combined
    assert 'sensors_astra.launch.py' in combined
    assert 'sensors_usb_rgb.launch.py' in combined
    assert 'map' in rviz_text
    assert 'odom' in rviz_text
    assert 'manual_anchor' in anchor_text


def test_t265_launch_uses_local_t265_driver_and_bridge():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    text = (root / 'launch' / 'sensors_t265.launch.py').read_text()

    assert 't265_pose_node' in text
    assert 't265_odom_bridge_node' in text
    assert '/camera/odom/sample' in text
    assert '/uav/odom' in text
    assert 'uav/base_link' in text


def test_astra_launch_contains_source_orbbec_bringup_and_ir_disabled_by_default():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    text = (root / 'launch' / 'sensors_astra.launch.py').read_text()

    assert 'astra_pro_plus.launch.xml' in text
    assert 'SOURCE_ORBBEC_PREFIXES' in text
    assert 'SOURCE_ORBBEC_LIBRARY_PATH' in text
    assert 'SOURCE_ORBBEC_PYTHONPATH' in text
    assert "'depth_registration': depth_registration" in text
    assert "'connection_delay': connection_delay" in text
    assert "DeclareLaunchArgument('depth_registration', default_value='true')" in text
    assert "DeclareLaunchArgument('connection_delay', default_value='1000')" in text
    assert "DeclareLaunchArgument('enable_point_cloud', default_value='true')" in text
    assert "DeclareLaunchArgument('enable_color_auto_exposure', default_value='false')" in text
    assert "DeclareLaunchArgument('color_fps', default_value='30')" in text
    assert "DeclareLaunchArgument('color_qos', default_value='SENSOR_DATA')" in text
    assert "DeclareLaunchArgument('depth_qos', default_value='SENSOR_DATA')" in text
    assert "EnvironmentVariable('LD_LIBRARY_PATH'" in text
    assert "EnvironmentVariable('PYTHONPATH'" in text
    assert "'enable_ir': 'false'" in text
    assert "'enable_depth': 'true'" in text
    assert "'enable_color': 'true'" in text


def test_usb_rgb_launch_contains_device_and_resolution():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    text = (root / 'launch' / 'sensors_usb_rgb.launch.py').read_text()
    assert '/dev/video' in text or 'video_device' in text
    assert 'image_width' in text
    assert 'image_height' in text
    assert 'pixel_format' in text or 'mjpeg' in text.lower()


def test_combined_launch_and_rviz_cover_required_views():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    launch_text = (root / 'launch' / 'uav_sensors_bringup.launch.py').read_text()
    rviz_text = (root / 'rviz' / 'uav_sensors_bringup.rviz').read_text()
    assert 'sensors_t265.launch.py' in launch_text
    assert 'sensors_astra.launch.py' in launch_text
    assert 'sensors_usb_rgb.launch.py' in launch_text
    assert '/camera/depth' in rviz_text or 'Depth' in rviz_text
    assert '/image_raw' in rviz_text or 'Image' in rviz_text
    assert 'TF' in rviz_text


def test_package_metadata_installs_launch_and_runtime_deps():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    setup_text = (root / 'setup.py').read_text()
    package_text = (root / 'package.xml').read_text()
    assert 'uav_sensors_bringup.rviz' in setup_text
    assert 'uav_coop_bringup.launch.py' in setup_text
    assert 'manual_anchor.yaml' in setup_text
    assert 'uav_coop_tf.env' in setup_text
    assert 'device_preflight = uav_bringup.device_preflight:main' in setup_text
    assert 'coop_health_check = uav_bringup.coop_health_check:main' in setup_text
    assert 'launch_ros' in package_text
    assert 'sensor_msgs' in package_text
    assert 'vision_msgs' in package_text
    assert 'uav_interfaces' in package_text
    assert 'coordination_manager' in package_text
    assert 'car_yolo' in package_text


def test_coop_bringup_launch_contains_full_pipeline_controls():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    text = (root / 'launch' / 'uav_coop_bringup.launch.py').read_text()

    assert 'sensors_astra.launch.py' in text
    assert 'sensors_t265.launch.py' in text
    assert 'device_preflight' in text
    assert 'run_preflight' in text
    assert 'OpaqueFunction(function=_run_preflight)' in text
    assert 'refusing to start partial graph' in text
    assert 'yolo_detector_node' in text
    assert 'uav_rgbd_target_pipeline.launch.py' in text
    assert 'shared_map_rviz.launch.py' in text
    assert "DeclareLaunchArgument('start_rviz', default_value='false')" in text
    assert "DeclareLaunchArgument('publish_rviz_status_markers', default_value='false')" in text
    assert "DeclareLaunchArgument('preflight', default_value='true')" in text
    assert "DeclareLaunchArgument('min_usbfs_memory_mb', default_value='128')" in text
    assert "DeclareLaunchArgument('astra_depth_usb_path', default_value='1-1.2.1')" in text
    assert "DeclareLaunchArgument('astra_rgb_usb_path', default_value='1-1.2.2')" in text
    assert "DeclareLaunchArgument('t265_ready_usb_path', default_value='1-1.4')" in text
    assert "DeclareLaunchArgument('t265_bootloader_usb_path', default_value='1-1.4')" in text
    assert "DeclareLaunchArgument('t265_ready_usb_ids', default_value='8087:0af3,8087:0b37')" in text
    assert "DeclareLaunchArgument('publish_camera_static_tf', default_value='true')" in text
    assert "DeclareLaunchArgument('publish_astra_link_static_tf', default_value='true')" in text
    assert 'static_transform_publisher' in text
    assert 'astra_link_static_tf' in text
    assert 'camera_link' in text
    assert "'depth_registration': 'true'" in text
    assert "'serial_number': 'ACRF3530049'" in text
    assert "'product_id': '0x060f'" in text
    assert "'connection_delay': '1000'" in text
    assert "DeclareLaunchArgument('astra_enable_color_auto_exposure', default_value='false')" in text
    assert "'enable_color_auto_exposure': LaunchConfiguration('astra_enable_color_auto_exposure')" in text
    assert "DeclareLaunchArgument('astra_color_qos', default_value='SENSOR_DATA')" in text
    assert "'color_qos': LaunchConfiguration('astra_color_qos')" in text
    assert "DeclareLaunchArgument('astra_depth_qos', default_value='SENSOR_DATA')" in text
    assert "'depth_qos': LaunchConfiguration('astra_depth_qos')" in text
    assert "'input_mode': 'topic'" in text
    assert "DeclareLaunchArgument('yolo_timer_hz', default_value='15.0')" in text
    assert "DeclareLaunchArgument('yolo_npu_core_mask', default_value='7')" in text
    assert "DeclareLaunchArgument('yolo_annotated_publish_hz', default_value='5.0')" in text
    assert "DeclareLaunchArgument('yolo_publish_annotated_image', default_value='true')" in text
    assert "DeclareLaunchArgument('yolo_draw_fps_overlay', default_value='true')" in text
    assert "'timer_hz': LaunchConfiguration('yolo_timer_hz')" in text
    assert "'npu_core_mask': LaunchConfiguration('yolo_npu_core_mask')" in text
    assert "'annotated_publish_hz': LaunchConfiguration('yolo_annotated_publish_hz')" in text
    assert "'publish_annotated_image': LaunchConfiguration('yolo_publish_annotated_image')" in text
    assert "'draw_fps_overlay': LaunchConfiguration('yolo_draw_fps_overlay')" in text
    assert "DeclareLaunchArgument('t265_publish_rate_hz', default_value='30.0')" in text
    assert "'publish_rate_hz': LaunchConfiguration('t265_publish_rate_hz')" in text
    assert "'publish_rviz_status_markers': LaunchConfiguration('publish_rviz_status_markers')" in text


def test_coop_health_check_script_covers_runtime_graph():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    text = (root / 'uav_bringup' / 'coop_health_check.py').read_text()

    assert '/camera/color/image_raw' in text
    assert '/camera/depth/image_raw' in text
    assert '/camera/odom/sample' in text
    assert '/uav/odom' in text
    assert '/yolo/detections' in text
    assert '/shared/projected_target' in text
    assert '/shared/uav_pose' in text
    assert '/shared/target_pose' in text
    assert 'map <- observed frame from' in text


def test_device_preflight_covers_fixed_usb_paths_and_t265_bootloader():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    text = (root / 'uav_bringup' / 'device_preflight.py').read_text()

    assert '1-1.2.1' in text
    assert '1-1.2.2' in text
    assert '1-1.4' in text
    assert '2bc5' in text
    assert '060f' in text
    assert '050f' in text
    assert '03e7:2150' in text
    assert '8087:0af3,8087:0b37' in text
    assert 'rs-enumerate-devices' in text
    assert 'rs-fw-update' in text
    assert 'usbfs_memory_mb' in text
    assert 'rs_output_reports_t265_ready' in text
    assert 'error booting t265' in text
    assert 'no device detected' in text


def test_uav_coop_scripts_are_detached_and_cover_rviz():
    root = Path('/home/elf/ros2_ws/src/uav_bringup')
    start_text = (root / 'scripts' / 'uav_coop_start.sh').read_text()
    stop_text = (root / 'scripts' / 'uav_coop_stop.sh').read_text()

    assert 'uav_coop_bringup.launch.py' in start_text
    assert 'setsid bash -c' in start_text
    assert 'set +u' in start_text
    assert 'start_rviz:=true' in start_text
    assert 'start_rviz:=false' in start_text
    assert 'publish_rviz_status_markers:=true' in start_text
    assert 'publish_rviz_status_markers:=false' in start_text
    assert 'XAUTHORITY' in start_text
    assert 'UAV_COOP_PID' in start_text
    assert 'UAV_COOP_LOG' in start_text
    assert 'UAV_COOP_TF_CONFIG' in start_text
    assert 'map_to_uav_odom_x' in start_text
    assert 'camera_tf_x' in start_text
    assert 'astra_link_tf_x' in start_text
    assert 'uav_coop_bringup.launch.py' in stop_text
    assert '/proc' in stop_text
    assert 'rviz2' in stop_text
    assert 't265_pose_node' in stop_text
