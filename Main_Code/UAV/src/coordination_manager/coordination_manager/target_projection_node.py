def make_projected_target(alignment_valid: bool, detection_valid: bool) -> dict:
    if not alignment_valid:
        return {'state': 'TARGET_PENDING', 'valid': False, 'reason': 'alignment_invalid'}
    if not detection_valid:
        return {'state': 'TARGET_PENDING', 'valid': False, 'reason': 'detection_invalid'}
    return {'state': 'TARGET_VALID', 'valid': True, 'reason': 'projection_ready'}


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from uav_interfaces.msg import AlignmentStatus, ProjectedTarget

    class TargetProjectionNode(Node):
        def __init__(self) -> None:
            super().__init__('target_projection_node')
            self._alignment_valid = False
            self._detection_valid = False
            self._projected_pub = self.create_publisher(ProjectedTarget, '/shared/projected_target', 10)
            self.create_subscription(AlignmentStatus, '/shared/alignment_status', self._on_alignment, 10)
            self.create_subscription(PoseStamped, '/uav/detections', self._on_detection, 10)
            self.create_timer(0.2, self._publish_projection)

        def _on_alignment(self, msg: AlignmentStatus) -> None:
            self._alignment_valid = msg.valid

        def _on_detection(self, _msg: PoseStamped) -> None:
            self._detection_valid = True

        def _publish_projection(self) -> None:
            state = make_projected_target(self._alignment_valid, self._detection_valid)
            msg = ProjectedTarget()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.valid = state['valid']
            msg.state = state['state']
            msg.reason = state['reason']
            msg.pose = PoseStamped()
            msg.pose.header = msg.header
            self._projected_pub.publish(msg)

    rclpy.init()
    node = TargetProjectionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
