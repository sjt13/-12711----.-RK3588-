import sys


sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')

from coordination_manager.shared_uav_pose_node import (  # noqa: E402
    odom_to_pose_stamped,
    odom_to_transform,
    parse_bool,
)


def make_odom():
    from nav_msgs.msg import Odometry

    msg = Odometry()
    msg.header.frame_id = 'uav/odom'
    msg.child_frame_id = 'uav/base_link'
    msg.pose.pose.position.x = 1.0
    msg.pose.pose.position.y = 2.0
    msg.pose.pose.position.z = 3.0
    msg.pose.pose.orientation.w = 1.0
    return msg


def test_parse_bool_handles_launch_strings():
    assert parse_bool(True) is True
    assert parse_bool('true') is True
    assert parse_bool('false') is False


def test_odom_to_transform_uses_odom_pose_and_frames():
    transform = odom_to_transform(make_odom())

    assert transform.header.frame_id == 'uav/odom'
    assert transform.child_frame_id == 'uav/base_link'
    assert transform.transform.translation.x == 1.0
    assert transform.transform.translation.y == 2.0
    assert transform.transform.translation.z == 3.0
    assert transform.transform.rotation.w == 1.0


def test_odom_to_transform_allows_frame_override():
    transform = odom_to_transform(make_odom(), parent_frame='odom_override', child_frame='base_override')

    assert transform.header.frame_id == 'odom_override'
    assert transform.child_frame_id == 'base_override'


def test_odom_to_pose_stamped_copies_pose():
    pose = odom_to_pose_stamped(make_odom(), frame_id='map')

    assert pose.header.frame_id == 'map'
    assert pose.pose.position.x == 1.0
    assert pose.pose.position.y == 2.0
    assert pose.pose.position.z == 3.0
    assert pose.pose.orientation.w == 1.0
