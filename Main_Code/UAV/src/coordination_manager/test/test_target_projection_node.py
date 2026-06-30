import sys


def test_projected_target_pending_without_alignment():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.target_projection_node import make_projected_target

    result = make_projected_target(alignment_valid=False, detection_valid=True)
    assert result['state'] == 'TARGET_PENDING'
    assert result['valid'] is False
    assert result['reason'] == 'alignment_invalid'


def test_projected_target_valid_with_alignment_and_detection():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.target_projection_node import make_projected_target

    result = make_projected_target(alignment_valid=True, detection_valid=True)
    assert result['state'] == 'TARGET_VALID'
    assert result['valid'] is True
    assert result['reason'] == 'projection_ready'
