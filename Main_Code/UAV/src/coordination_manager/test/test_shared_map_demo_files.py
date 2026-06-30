from pathlib import Path


def test_coordination_manager_package_files_exist():
    root = Path('/home/elf/ros2_ws/src/coordination_manager')
    assert (root / 'package.xml').exists()
    assert (root / 'setup.py').exists()
    assert (root / 'setup.cfg').exists()
    assert (root / 'resource' / 'coordination_manager').exists()
    assert (root / 'coordination_manager' / '__init__.py').exists()


def test_launch_and_rviz_files_exist_with_required_keywords():
    root = Path('/home/elf/ros2_ws/src/coordination_manager')
    launch_text = (root / 'launch' / 'shared_map_demo.launch.py').read_text()
    rviz_text = (root / 'rviz' / 'uav_shared_map.rviz').read_text()

    assert 'global_alignment_node' in launch_text
    assert 'target_projection_node' in launch_text
    assert 'target_manager_node' in launch_text
    assert '/map' in rviz_text
    assert '/shared/target_pose' in rviz_text
    assert 'uav/odom' in rviz_text


def test_rgbd_pipeline_launch_file_exists_with_required_nodes():
    root = Path('/home/elf/ros2_ws/src/coordination_manager')
    launch_text = (root / 'launch' / 'uav_rgbd_target_pipeline.launch.py').read_text()
    setup_text = (root / 'setup.py').read_text()

    assert 'global_alignment_node' in launch_text
    assert 'shared_uav_pose_node' in launch_text
    assert 'rgbd_target_projection_node' in launch_text
    assert 'target_manager_node' in launch_text
    assert '/yolo/detections' in launch_text
    assert '/camera/depth/image_raw' in launch_text
    assert '/shared/uav_pose' in launch_text
    assert 'rgbd_target_projection_node = coordination_manager.rgbd_target_projection_node:main' in setup_text
    assert 'shared_uav_pose_node = coordination_manager.shared_uav_pose_node:main' in setup_text


def test_rviz_includes_shared_uav_pose():
    root = Path('/home/elf/ros2_ws/src/coordination_manager')
    rviz_text = (root / 'rviz' / 'uav_shared_map.rviz').read_text()

    assert '/shared/uav_pose' in rviz_text


def test_detailed_rviz_and_rviz_launch_are_installed():
    root = Path('/home/elf/ros2_ws/src/coordination_manager')
    detailed_rviz = (root / 'rviz' / 'uav_shared_map_detailed.rviz').read_text()
    rviz_launch = (root / 'launch' / 'shared_map_rviz.launch.py').read_text()
    setup_text = (root / 'setup.py').read_text()
    package_text = (root / 'package.xml').read_text()

    assert '/shared/uav_pose' in detailed_rviz
    assert '/shared/target_pose' in detailed_rviz
    assert '/shared/rviz_markers' in detailed_rviz
    assert '/yolo/image_annotated' in detailed_rviz
    assert '/camera/color/image_raw' in detailed_rviz
    assert '/camera/depth/image_raw' in detailed_rviz
    assert 'rviz2' in rviz_launch
    assert 'uav_shared_map_detailed.rviz' in rviz_launch
    assert 'shared_map_rviz.launch.py' in setup_text
    assert 'uav_shared_map_detailed.rviz' in setup_text
    assert 'rviz_status_marker_node = coordination_manager.rviz_status_marker_node:main' in setup_text
    assert '<depend>visualization_msgs</depend>' in package_text
