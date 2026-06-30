import copy
import math
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


class T265OdomBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__('t265_odom_bridge_node')
        self.declare_parameter('input_topic', '/camera/odom/sample')
        self.declare_parameter('output_topic', '/uav/odom')
        self.declare_parameter('output_frame_id', 'uav/odom')
        self.declare_parameter('output_child_frame_id', 'uav/base_link')
        self.declare_parameter('preserve_input_frames', False)
        self.declare_parameter('convert_realsense_to_ros_frame', True)

        sensor_qos = QoSProfile(depth=20)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        sensor_qos.history = HistoryPolicy.KEEP_LAST

        self._publisher = self.create_publisher(
            Odometry,
            self.get_parameter('output_topic').get_parameter_value().string_value,
            10,
        )
        self._latest_msg: Optional[Odometry] = None
        self._subscription = self.create_subscription(
            Odometry,
            self.get_parameter('input_topic').get_parameter_value().string_value,
            self._on_odom,
            sensor_qos,
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._latest_msg = msg
        out = copy.deepcopy(msg)
        preserve = self.get_parameter('preserve_input_frames').get_parameter_value().bool_value
        if not preserve:
            out.header.frame_id = self.get_parameter('output_frame_id').get_parameter_value().string_value
            out.child_frame_id = self.get_parameter('output_child_frame_id').get_parameter_value().string_value
        if self.get_parameter('convert_realsense_to_ros_frame').get_parameter_value().bool_value:
            self._convert_realsense_to_ros_frame(out)
        self._publisher.publish(out)

    @staticmethod
    def _convert_realsense_to_ros_frame(msg: Odometry) -> None:
        # T265 pose data is expressed in its tracking camera frame. Convert it
        # to ROS body/world convention used by the rest of this project:
        # RealSense +X right, +Y up, +Z backward -> ROS +X forward, +Y left, +Z up.
        pos = msg.pose.pose.position
        pos.x, pos.y, pos.z = -pos.z, -pos.x, pos.y

        ori = msg.pose.pose.orientation
        q = _quat_normalize((ori.x, ori.y, ori.z, ori.w))
        converted = _quat_multiply(_quat_multiply(ROT_REALSENSE_TO_ROS, q), ROT_ROS_TO_REALSENSE)
        ori.x, ori.y, ori.z, ori.w = _quat_normalize(converted)

        linear = msg.twist.twist.linear
        linear.x, linear.y, linear.z = -linear.z, -linear.x, linear.y
        angular = msg.twist.twist.angular
        angular.x, angular.y, angular.z = -angular.z, -angular.x, angular.y


def _quat_normalize(q):
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0:
        return 0.0, 0.0, 0.0, 1.0
    return x / norm, y / norm, z / norm, w / norm


def _quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


ROT_REALSENSE_TO_ROS = _quat_normalize((0.5, -0.5, -0.5, 0.5))
ROT_ROS_TO_REALSENSE = (-ROT_REALSENSE_TO_ROS[0], -ROT_REALSENSE_TO_ROS[1], -ROT_REALSENSE_TO_ROS[2], ROT_REALSENSE_TO_ROS[3])


def main() -> None:
    rclpy.init()
    node = T265OdomBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
