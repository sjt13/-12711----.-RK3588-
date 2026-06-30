import sys


sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')

from coordination_manager.rviz_status_marker_node import format_xyz, target_status  # noqa: E402


def test_format_xyz_handles_missing_pose():
    assert format_xyz(None) == 'unavailable'


def test_format_xyz_formats_pose_position():
    from geometry_msgs.msg import PoseStamped

    pose = PoseStamped()
    pose.pose.position.x = 1.234
    pose.pose.position.y = -2.345
    pose.pose.position.z = 0.5

    assert format_xyz(pose) == 'x=1.23, y=-2.35, z=0.50'


def test_target_status_summarizes_validity_and_reason():
    assert target_status(True, 'rgbd_projection_ready') == 'valid: rgbd_projection_ready'
    assert target_status(False, '') == 'pending: no reason'
