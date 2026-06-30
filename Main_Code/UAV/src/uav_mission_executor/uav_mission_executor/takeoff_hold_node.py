#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node


class TakeoffHoldNode(Node):
    def __init__(self) -> None:
        super().__init__('uav_takeoff_hold_node')
        self.declare_parameter('confirm_fly', False)
        self.declare_parameter('target_altitude_m', 1.0)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('prestream_sec', 3.0)
        self.declare_parameter('takeoff_timeout_sec', 30.0)
        self.declare_parameter('position_tolerance_m', 0.20)

        self.state = State()
        self.local_pose = None
        self.target_pose = PoseStamped()

        self.state_sub = self.create_subscription(State, '/mavros/state', self._state_cb, 10)
        self.pose_sub = self.create_subscription(PoseStamped, '/mavros/local_position/pose', self._pose_cb, 10)
        self.setpoint_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.set_mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.arming_cli = self.create_client(CommandBool, '/mavros/cmd/arming')

    def _state_cb(self, msg: State) -> None:
        self.state = msg

    def _pose_cb(self, msg: PoseStamped) -> None:
        self.local_pose = msg

    def _publish_target(self) -> None:
        self.target_pose.header.stamp = self.get_clock().now().to_msg()
        self.target_pose.header.frame_id = 'map'
        self.setpoint_pub.publish(self.target_pose)

    def _wait_for_services(self, timeout_sec: float = 8.0) -> bool:
        end_time = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < end_time:
            if self.set_mode_cli.service_is_ready() and self.arming_cli.service_is_ready():
                return True
            self.set_mode_cli.wait_for_service(timeout_sec=0.2)
            self.arming_cli.wait_for_service(timeout_sec=0.2)
        return False

    def _call_set_mode(self, mode: str) -> bool:
        req = SetMode.Request()
        req.custom_mode = mode
        future = self.set_mode_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        return bool(future.done() and future.result() and future.result().mode_sent)

    def _call_arm(self, arm: bool) -> bool:
        req = CommandBool.Request()
        req.value = arm
        future = self.arming_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        return bool(future.done() and future.result() and future.result().success)

    def run(self) -> int:
        if not self.get_parameter('confirm_fly').value:
            self.get_logger().error('confirm_fly is false; refusing to arm or take off.')
            return 2

        target_alt = float(self.get_parameter('target_altitude_m').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        prestream_sec = float(self.get_parameter('prestream_sec').value)
        timeout_sec = float(self.get_parameter('takeoff_timeout_sec').value)
        tolerance = float(self.get_parameter('position_tolerance_m').value)
        rate = self.create_rate(rate_hz)

        self.get_logger().info('Waiting for FCU connection and local pose...')
        wait_start = time.monotonic()
        while rclpy.ok() and time.monotonic() - wait_start < 20.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state.connected and self.local_pose is not None:
                break
        if not self.state.connected or self.local_pose is None:
            self.get_logger().error('FCU/local pose not ready; aborting takeoff command.')
            return 3
        if not self._wait_for_services():
            self.get_logger().error('MAVROS services are not ready; aborting takeoff command.')
            return 4

        self.target_pose.pose.position.x = self.local_pose.pose.position.x
        self.target_pose.pose.position.y = self.local_pose.pose.position.y
        self.target_pose.pose.position.z = target_alt
        self.target_pose.pose.orientation = self.local_pose.pose.orientation

        self.get_logger().info(f'Pre-streaming setpoints for {prestream_sec:.1f}s before OFFBOARD.')
        pre_end = time.monotonic() + prestream_sec
        while rclpy.ok() and time.monotonic() < pre_end:
            self._publish_target()
            rclpy.spin_once(self, timeout_sec=0.0)
            rate.sleep()

        if not self._call_set_mode('OFFBOARD'):
            self.get_logger().error('Failed to switch to OFFBOARD mode.')
            return 5
        if not self._call_arm(True):
            self.get_logger().error('Failed to arm vehicle.')
            return 6

        self.get_logger().info(f'Takeoff setpoint active: z={target_alt:.2f} m.')
        start = time.monotonic()
        reached = False
        while rclpy.ok() and time.monotonic() - start < timeout_sec:
            self._publish_target()
            rclpy.spin_once(self, timeout_sec=0.0)
            if self.local_pose is not None:
                dz = abs(self.local_pose.pose.position.z - target_alt)
                if math.isfinite(dz) and dz <= tolerance:
                    reached = True
                    break
            rate.sleep()

        if reached:
            self.get_logger().info('Target altitude reached; holding position.')
        else:
            self.get_logger().warning('Takeoff timeout reached; continuing to hold target setpoint.')

        while rclpy.ok():
            self._publish_target()
            rclpy.spin_once(self, timeout_sec=0.0)
            rate.sleep()
        return 0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TakeoffHoldNode()
    try:
        code = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
