import math


def parse_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def yaw_to_quaternion(yaw: float) -> dict:
    half_yaw = yaw * 0.5
    return {
        'x': 0.0,
        'y': 0.0,
        'z': math.sin(half_yaw),
        'w': math.cos(half_yaw),
    }


def make_alignment_status(
    has_map: bool,
    has_visual_fix: bool,
    manual_alignment_valid: bool = False,
    require_map: bool = True,
) -> dict:
    if manual_alignment_valid and (has_map or not require_map):
        return {
            'state': 'ALIGNMENT_VALID',
            'valid': True,
            'reason': 'manual_alignment_ready',
        }
    if has_map and has_visual_fix:
        return {
            'state': 'ALIGNMENT_VALID',
            'valid': True,
            'reason': 'visual_alignment_ready',
        }
    return {
        'state': 'ALIGNMENT_PENDING',
        'valid': False,
        'reason': 'waiting_for_map_and_visual_fix',
    }


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import OccupancyGrid
    from geometry_msgs.msg import TransformStamped
    from uav_interfaces.msg import AlignmentStatus
    from tf2_ros import TransformBroadcaster

    class GlobalAlignmentNode(Node):
        def __init__(self) -> None:
            super().__init__('global_alignment_node')
            self.declare_parameter('map_frame', 'uav_map')
            self.declare_parameter('map_topic', '/uav/map')
            self.declare_parameter('status_topic', '/uav/shared/alignment_status')
            self.declare_parameter('uav_odom_frame', 'uav/odom')
            self.declare_parameter('require_map', True)
            self.declare_parameter('manual_alignment_valid', False)
            self.declare_parameter('map_to_uav_odom_x', 0.0)
            self.declare_parameter('map_to_uav_odom_y', 0.0)
            self.declare_parameter('map_to_uav_odom_z', 0.0)
            self.declare_parameter('map_to_uav_odom_yaw', 0.0)

            self._has_map = False
            self._has_visual_fix = False
            self._map_frame = self.get_parameter('map_frame').value
            self._uav_odom_frame = self.get_parameter('uav_odom_frame').value
            self._require_map = parse_bool(self.get_parameter('require_map').value)
            self._status_pub = self.create_publisher(
                AlignmentStatus, self.get_parameter('status_topic').value, 10
            )
            self._tf_broadcaster = TransformBroadcaster(self)
            self.create_subscription(
                OccupancyGrid, self.get_parameter('map_topic').value, self._on_map, 10
            )
            self.create_timer(0.2, self._publish_status)

        def _on_map(self, _msg: OccupancyGrid) -> None:
            self._has_map = True

        def _publish_status(self) -> None:
            manual_alignment_valid = parse_bool(self.get_parameter('manual_alignment_valid').value)
            state = make_alignment_status(
                self._has_map,
                self._has_visual_fix,
                manual_alignment_valid=manual_alignment_valid,
                require_map=self._require_map,
            )
            msg = AlignmentStatus()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._map_frame
            msg.state = state['state']
            msg.valid = state['valid']
            msg.reason = state['reason']
            msg.map_to_uav_odom = TransformStamped()
            msg.map_to_uav_odom.header = msg.header
            msg.map_to_uav_odom.child_frame_id = self._uav_odom_frame
            msg.map_to_uav_odom.transform.translation.x = float(
                self.get_parameter('map_to_uav_odom_x').value
            )
            msg.map_to_uav_odom.transform.translation.y = float(
                self.get_parameter('map_to_uav_odom_y').value
            )
            msg.map_to_uav_odom.transform.translation.z = float(
                self.get_parameter('map_to_uav_odom_z').value
            )
            quaternion = yaw_to_quaternion(float(self.get_parameter('map_to_uav_odom_yaw').value))
            msg.map_to_uav_odom.transform.rotation.x = quaternion['x']
            msg.map_to_uav_odom.transform.rotation.y = quaternion['y']
            msg.map_to_uav_odom.transform.rotation.z = quaternion['z']
            msg.map_to_uav_odom.transform.rotation.w = quaternion['w']
            self._status_pub.publish(msg)
            if msg.valid:
                self._tf_broadcaster.sendTransform(msg.map_to_uav_odom)

    rclpy.init()
    node = GlobalAlignmentNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
