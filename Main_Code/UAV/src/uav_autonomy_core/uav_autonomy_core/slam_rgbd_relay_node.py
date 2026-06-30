#!/usr/bin/env python3
import copy
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image


def sensor_qos(depth: int = 5) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


class SlamRgbdRelay(Node):
    def __init__(self) -> None:
        super().__init__('slam_rgbd_relay_node')
        self.declare_parameter('color_image_in', '/uav/camera/color/image_raw')
        self.declare_parameter('depth_image_in', '/uav/camera/depth/image_raw')
        self.declare_parameter('color_info_in', '/uav/camera/color/camera_info')
        self.declare_parameter('depth_info_in', '/uav/camera/depth/camera_info')
        self.declare_parameter('color_image_out', '/uav/slam/rgb/image_raw')
        self.declare_parameter('depth_image_out', '/uav/slam/depth/image_raw')
        self.declare_parameter('camera_info_out', '/uav/slam/rgb/camera_info')
        self.declare_parameter('frame_id', 'uav/color_optical_frame')
        self.declare_parameter('publish_hz', 10.0)

        self.frame_id = str(self.get_parameter('frame_id').value)
        self.last_color_info: Optional[CameraInfo] = None
        self.last_depth_info: Optional[CameraInfo] = None
        self.last_color: Optional[Image] = None
        self.last_depth: Optional[Image] = None
        publish_hz = max(0.5, float(self.get_parameter('publish_hz').value))

        self.color_pub = self.create_publisher(
            Image, str(self.get_parameter('color_image_out').value), sensor_qos())
        self.depth_pub = self.create_publisher(
            Image, str(self.get_parameter('depth_image_out').value), sensor_qos())
        self.info_pub = self.create_publisher(
            CameraInfo, str(self.get_parameter('camera_info_out').value), sensor_qos())

        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('color_info_in').value),
            self._color_info_cb,
            sensor_qos(),
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter('depth_info_in').value),
            self._depth_info_cb,
            sensor_qos(),
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('color_image_in').value),
            self._color_cb,
            sensor_qos(),
        )
        self.create_subscription(
            Image,
            str(self.get_parameter('depth_image_in').value),
            self._depth_cb,
            sensor_qos(),
        )
        self.create_timer(1.0 / publish_hz, self._publish_pair)

    def _normalize_info(self, msg: CameraInfo) -> CameraInfo:
        out = CameraInfo()
        out.header = msg.header
        out.header.frame_id = self.frame_id
        out.height = msg.height
        out.width = msg.width
        out.distortion_model = msg.distortion_model
        out.d = list(msg.d)
        out.k = msg.k
        out.r = msg.r
        out.p = msg.p
        out.binning_x = msg.binning_x
        out.binning_y = msg.binning_y
        out.roi = msg.roi
        return out

    def _color_info_cb(self, msg: CameraInfo) -> None:
        self.last_color_info = self._normalize_info(msg)

    def _depth_info_cb(self, msg: CameraInfo) -> None:
        self.last_depth_info = self._normalize_info(msg)

    def _color_cb(self, msg: Image) -> None:
        self.last_color = msg

    def _depth_cb(self, msg: Image) -> None:
        self.last_depth = msg

    def _publish_pair(self) -> None:
        if self.last_color is None or self.last_depth is None:
            return
        stamp = self.get_clock().now().to_msg()

        color = copy.copy(self.last_color)
        color.header = copy.copy(self.last_color.header)
        color.header.stamp = stamp
        color.header.frame_id = self.frame_id

        depth = copy.copy(self.last_depth)
        depth.header = copy.copy(self.last_depth.header)
        depth.header.stamp = stamp
        depth.header.frame_id = self.frame_id

        self.color_pub.publish(color)
        self.depth_pub.publish(depth)

        info = self.last_color_info or self.last_depth_info
        if info is not None:
            info_out = self._normalize_info(info)
            info_out.header.stamp = stamp
            self.info_pub.publish(info_out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SlamRgbdRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
