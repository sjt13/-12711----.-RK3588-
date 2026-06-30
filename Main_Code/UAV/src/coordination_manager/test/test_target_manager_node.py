import sys


def test_should_not_publish_when_alignment_invalid():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.target_manager_node import should_publish_target

    assert should_publish_target(alignment_valid=False, target_valid=True) is False


def test_should_not_publish_when_target_invalid():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.target_manager_node import should_publish_target

    assert should_publish_target(alignment_valid=True, target_valid=False) is False


def test_should_publish_when_both_valid():
    sys.path.insert(0, '/home/elf/ros2_ws/src/coordination_manager')
    from coordination_manager.target_manager_node import should_publish_target

    assert should_publish_target(alignment_valid=True, target_valid=True) is True
