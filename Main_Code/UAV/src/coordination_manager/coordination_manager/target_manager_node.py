def should_publish_target(alignment_valid: bool, target_valid: bool) -> bool:
    return alignment_valid and target_valid


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def main() -> None:
    import math

    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from uav_interfaces.msg import AlignmentStatus, ProjectedTarget

    def copy_pose_stamped(src: PoseStamped) -> PoseStamped:
        dst = PoseStamped()
        dst.header.stamp = src.header.stamp
        dst.header.frame_id = src.header.frame_id
        dst.pose.position.x = src.pose.position.x
        dst.pose.position.y = src.pose.position.y
        dst.pose.position.z = src.pose.position.z
        dst.pose.orientation.x = src.pose.orientation.x
        dst.pose.orientation.y = src.pose.orientation.y
        dst.pose.orientation.z = src.pose.orientation.z
        dst.pose.orientation.w = src.pose.orientation.w
        return dst

    def pose_distance(a: PoseStamped, b: PoseStamped) -> float:
        dx = a.pose.position.x - b.pose.position.x
        dy = a.pose.position.y - b.pose.position.y
        dz = a.pose.position.z - b.pose.position.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    class TargetManagerNode(Node):
        def __init__(self) -> None:
            super().__init__('target_manager_node')
            self.declare_parameter('hold_last_valid_target', True)
            self.declare_parameter('republish_rate_hz', 10.0)
            self.declare_parameter('position_deadband_m', 0.08)
            self.declare_parameter('position_smoothing_alpha', 0.25)
            self.declare_parameter('large_jump_m', 0.8)
            self.declare_parameter('candidate_gate_m', 0.35)
            self.declare_parameter('candidate_required_count', 3)
            self.declare_parameter('target_pose_topic', '/uav/shared/target_pose')
            self.declare_parameter('alignment_topic', '/uav/shared/alignment_status')
            self.declare_parameter('projected_target_topic', '/uav/shared/projected_target')
            self._alignment_valid = False
            self._latest_target = None
            self._candidate_target = None
            self._candidate_count = 0
            self._hold_last_valid_target = bool(self.get_parameter('hold_last_valid_target').value)
            self._position_deadband_m = max(0.0, float(self.get_parameter('position_deadband_m').value))
            self._position_smoothing_alpha = clamp(float(self.get_parameter('position_smoothing_alpha').value), 0.0, 1.0)
            self._large_jump_m = max(self._position_deadband_m, float(self.get_parameter('large_jump_m').value))
            self._candidate_gate_m = max(self._position_deadband_m, float(self.get_parameter('candidate_gate_m').value))
            self._candidate_required_count = max(1, int(self.get_parameter('candidate_required_count').value))
            self._target_pub = self.create_publisher(
                PoseStamped, self.get_parameter('target_pose_topic').value, 10
            )
            self.create_subscription(
                AlignmentStatus, self.get_parameter('alignment_topic').value, self._on_alignment, 10
            )
            self.create_subscription(
                ProjectedTarget,
                self.get_parameter('projected_target_topic').value,
                self._on_projected_target,
                10,
            )
            republish_rate_hz = float(self.get_parameter('republish_rate_hz').value)
            self.create_timer(1.0 / max(republish_rate_hz, 0.1), self._republish_latest_target)

        def _on_alignment(self, msg: AlignmentStatus) -> None:
            self._alignment_valid = msg.valid

        def _on_projected_target(self, msg: ProjectedTarget) -> None:
            if should_publish_target(self._alignment_valid, msg.valid):
                self._latest_target = self._stabilize_target(msg.pose)
                self._target_pub.publish(self._fresh_target())
            elif not self._hold_last_valid_target:
                self._latest_target = None

        def _stabilize_target(self, incoming: PoseStamped) -> PoseStamped:
            incoming_copy = copy_pose_stamped(incoming)
            if self._latest_target is None:
                self._candidate_target = None
                self._candidate_count = 0
                return incoming_copy

            distance = pose_distance(incoming_copy, self._latest_target)
            if distance <= self._position_deadband_m:
                self._candidate_target = None
                self._candidate_count = 0
                return copy_pose_stamped(self._latest_target)
            if distance >= self._large_jump_m:
                if self._candidate_target is not None and pose_distance(incoming_copy, self._candidate_target) <= self._candidate_gate_m:
                    self._candidate_count += 1
                else:
                    self._candidate_target = incoming_copy
                    self._candidate_count = 1
                if self._candidate_count >= self._candidate_required_count:
                    accepted = copy_pose_stamped(incoming_copy)
                    self._candidate_target = None
                    self._candidate_count = 0
                    return accepted
                return copy_pose_stamped(self._latest_target)

            self._candidate_target = None
            self._candidate_count = 0
            alpha = self._position_smoothing_alpha
            filtered = copy_pose_stamped(incoming_copy)
            filtered.pose.position.x = self._latest_target.pose.position.x + alpha * (
                incoming_copy.pose.position.x - self._latest_target.pose.position.x
            )
            filtered.pose.position.y = self._latest_target.pose.position.y + alpha * (
                incoming_copy.pose.position.y - self._latest_target.pose.position.y
            )
            filtered.pose.position.z = self._latest_target.pose.position.z + alpha * (
                incoming_copy.pose.position.z - self._latest_target.pose.position.z
            )
            return filtered

        def _fresh_target(self) -> PoseStamped:
            target = copy_pose_stamped(self._latest_target)
            target.header.stamp = self.get_clock().now().to_msg()
            return target

        def _republish_latest_target(self) -> None:
            if self._latest_target is None:
                return
            self._target_pub.publish(self._fresh_target())

    rclpy.init()
    node = TargetManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
