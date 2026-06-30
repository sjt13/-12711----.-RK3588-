from pathlib import Path
import sys


def test_alignment_and_projection_msgs_exist():
    root = Path('/home/elf/ros2_ws/src/uav_interfaces/msg')
    alignment = root / 'AlignmentStatus.msg'
    projected = root / 'ProjectedTarget.msg'

    assert alignment.exists(), 'AlignmentStatus.msg missing'
    assert projected.exists(), 'ProjectedTarget.msg missing'

    alignment_text = alignment.read_text()
    projected_text = projected.read_text()

    assert 'string state' in alignment_text
    assert 'geometry_msgs/TransformStamped map_to_uav_odom' in alignment_text
    assert 'geometry_msgs/PoseStamped pose' in projected_text
    assert 'bool valid' in projected_text


def test_make_alignment_status_pending_without_map_and_fix():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.global_alignment_node import make_alignment_status

    result = make_alignment_status(has_map=False, has_visual_fix=False)
    assert result['state'] == 'ALIGNMENT_PENDING'
    assert result['valid'] is False
    assert result['reason'] == 'waiting_for_map_and_visual_fix'


def test_make_alignment_status_valid_with_map_and_fix():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.global_alignment_node import make_alignment_status

    result = make_alignment_status(has_map=True, has_visual_fix=True)
    assert result['state'] == 'ALIGNMENT_VALID'
    assert result['valid'] is True
    assert result['reason'] == 'visual_alignment_ready'


def test_make_alignment_status_valid_with_manual_alignment_without_map_requirement():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.global_alignment_node import make_alignment_status

    result = make_alignment_status(
        has_map=False,
        has_visual_fix=False,
        manual_alignment_valid=True,
        require_map=False,
    )
    assert result['state'] == 'ALIGNMENT_VALID'
    assert result['valid'] is True
    assert result['reason'] == 'manual_alignment_ready'


def test_yaw_to_quaternion_for_zero_yaw():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.global_alignment_node import yaw_to_quaternion

    result = yaw_to_quaternion(0.0)
    assert result == {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
