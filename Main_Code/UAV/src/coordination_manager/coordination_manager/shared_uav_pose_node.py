from typing import Optional


def parse_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def odom_to_transform(odom_msg, parent_frame: Optional[str] = None, child_frame: Optional[str] = None):
    from geometry_msgs.msg import TransformStamped

    transform = TransformStamped()
    transform.header = odom_msg.header
    if parent_frame:
        transform.header.frame_id = parent_frame
    transform.child_frame_id = child_frame or odom_msg.child_frame_id
    transform.transform.translation.x = odom_msg.pose.pose.position.x
    transform.transform.translation.y = odom_msg.pose.pose.position.y
    transform.transform.translation.z = odom_msg.pose.pose.position.z
    transform.transform.rotation = odom_msg.pose.pose.orientation
    return transform


def odom_to_pose_stamped(odom_msg, frame_id: Optional[str] = None):
    from geometry_msgs.msg import PoseStamped

    pose = PoseStamped()
    pose.header = odom_msg.header
    if frame_id:
        pose.header.frame_id = frame_id
    pose.pose = odom_msg.pose.pose
    return pose


def main() -> None:
    import rclpy
    import tf2_geometry_msgs
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import TransformBroadcaster

    class SharedUavPoseNode(Node):
        def __init__(self) -> None:
            super().__init__('shared_uav_pose_node')
            self.declare_parameter('odom_topic', '/uav/odom')
            self.declare_parameter('shared_pose_topic', '/uav/shared/uav_pose')
            self.declare_parameter('target_frame', 'uav_map')
            self.declare_parameter('odom_frame', 'uav/odom')
            self.declare_parameter('base_frame', 'uav/base_link')
            self.declare_parameter('publish_odom_tf', True)
            self.declare_parameter('require_target_frame', True)
            self.declare_parameter('tf_timeout_sec', 0.2)

            self._target_frame = self.get_parameter('target_frame').value
            self._odom_frame = self.get_parameter('odom_frame').value
            self._base_frame = self.get_parameter('base_frame').value
            self._publish_odom_tf = parse_bool(self.get_parameter('publish_odom_tf').value)
            self._require_target_frame = parse_bool(self.get_parameter('require_target_frame').value)
            tf_timeout_sec = float(self.get_parameter('tf_timeout_sec').value)
            self._tf_timeout = Duration(nanoseconds=int(tf_timeout_sec * 1e9))

            self._tf_broadcaster = TransformBroadcaster(self)
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
            self._pose_pub = self.create_publisher(
                PoseStamped,
                self.get_parameter('shared_pose_topic').value,
                10,
            )

            sensor_qos = QoSProfile(depth=20)
            sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
            sensor_qos.history = HistoryPolicy.KEEP_LAST
            self.create_subscription(
                Odometry,
                self.get_parameter('odom_topic').value,
                self._on_odom,
                sensor_qos,
            )
            self.get_logger().info(
                'shared_uav_pose_node 已启动: '
                f'odom={self.get_parameter("odom_topic").value}, '
                f'shared_pose={self.get_parameter("shared_pose_topic").value}, '
                f'target_frame={self._target_frame}, publish_odom_tf={self._publish_odom_tf}'
            )

        def _on_odom(self, msg: Odometry) -> None:
            parent_frame = msg.header.frame_id or self._odom_frame
            child_frame = msg.child_frame_id or self._base_frame

            if self._publish_odom_tf:
                self._tf_broadcaster.sendTransform(
                    odom_to_transform(msg, parent_frame=parent_frame, child_frame=child_frame)
                )

            pose_in_odom = odom_to_pose_stamped(msg, frame_id=parent_frame)
            if pose_in_odom.header.frame_id == self._target_frame:
                self._pose_pub.publish(pose_in_odom)
                return

            try:
                transform = self._tf_buffer.lookup_transform(
                    self._target_frame,
                    pose_in_odom.header.frame_id,
                    rclpy.time.Time(),
                    timeout=self._tf_timeout,
                )
                pose_in_target = tf2_geometry_msgs.do_transform_pose_stamped(pose_in_odom, transform)
                self._pose_pub.publish(pose_in_target)
            except Exception as exc:  # noqa: BLE001 - TF exceptions have several concrete types.
                if self._require_target_frame:
                    self.get_logger().warning(
                        f'无法将 UAV pose 转到 {self._target_frame}: {exc}',
                        throttle_duration_sec=2.0,
                    )
                    return
                self._pose_pub.publish(pose_in_odom)

    rclpy.init()
    node = SharedUavPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
