import math
import sys

import numpy as np


sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')

from coordination_manager.rgbd_target_projection_node import (  # noqa: E402
    best_detection,
    candidate_confirmation_reached,
    image_msg_to_depth_array,
    normalize_depth_m,
    pixel_to_camera_point,
    select_depth_for_detection,
    select_depth_from_window,
    stamp_to_nanoseconds,
    target_height_in_range,
)


def test_normalize_depth_m_converts_uint16_millimeters_to_meters():
    assert normalize_depth_m(1200, '16UC1') == 1.2
    assert normalize_depth_m(900, 'Y11') == 0.9


def test_normalize_depth_m_keeps_float_depth_in_meters():
    assert normalize_depth_m(1.25, '32FC1') == 1.25


def test_normalize_depth_m_rejects_zero_depth():
    assert math.isnan(normalize_depth_m(0, '16UC1'))


def test_stamp_to_nanoseconds_combines_seconds_and_nanoseconds():
    class Stamp:
        sec = 12
        nanosec = 345

    assert stamp_to_nanoseconds(Stamp()) == 12_000_000_345


def test_pixel_to_camera_point_uses_pinhole_intrinsics():
    x, y, z = pixel_to_camera_point(
        u=330.0,
        v=250.0,
        depth_m=2.0,
        fx=500.0,
        fy=500.0,
        cx=320.0,
        cy=240.0,
    )

    assert x == 0.04
    assert y == 0.04
    assert z == 2.0


def test_select_depth_from_window_uses_median_valid_depth():
    depth = np.array([
        [0, 1000, 2000],
        [0, 1500, 0],
        [4000, 0, 3000],
    ], dtype=np.uint16)

    assert select_depth_from_window(depth, 1, 1, 1, '16UC1') == 2.0


def test_select_depth_for_detection_falls_back_to_inner_bbox_when_center_is_invalid():
    depth = np.zeros((21, 21), dtype=np.uint16)
    depth[3:18, 3:18] = 1800
    depth[8:13, 8:13] = 0

    assert select_depth_for_detection(depth, 10, 10, 40, 40, 2, '16UC1') == 1.8


def test_select_depth_for_detection_prefers_valid_center_depth():
    depth = np.full((21, 21), 3000, dtype=np.uint16)
    depth[8:13, 8:13] = 1200

    assert select_depth_for_detection(depth, 10, 10, 40, 40, 2, '16UC1') == 1.2


def test_image_msg_to_depth_array_uses_numpy_view_without_cv_bridge():
    from sensor_msgs.msg import Image

    msg = Image()
    msg.height = 2
    msg.width = 3
    msg.encoding = '16UC1'
    msg.step = 8
    msg.data = np.array([
        [1000, 2000, 3000, 9999],
        [4000, 5000, 6000, 9999],
    ], dtype=np.uint16).tobytes()

    depth = image_msg_to_depth_array(msg)

    assert depth.shape == (2, 3)
    assert depth[0, 0] == 1000
    assert depth[1, 2] == 6000


def test_best_detection_returns_none_for_empty_input():
    assert best_detection([], set()) is None


def test_target_height_range_supports_ground_and_table_start_origins():
    assert target_height_in_range(0.0, -3.0, 3.0)
    assert target_height_in_range(-0.8, -3.0, 3.0)
    assert target_height_in_range(0.8, -3.0, 3.0)
    assert not target_height_in_range(-3.1, -3.0, 3.0)
    assert not target_height_in_range(3.1, -3.0, 3.0)


def test_single_valid_detection_can_confirm_new_target_immediately():
    assert candidate_confirmation_reached(1, 1)
    assert not candidate_confirmation_reached(1, 2)
