import math
from typing import Iterable, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from uav_interfaces.msg import HealthReport


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def angle_in_sector(angle: float, center: float, half_width: float) -> bool:
    return abs(normalize_angle(angle - center)) <= half_width


def finite_min(values: Iterable[float]) -> Optional[float]:
    finite = [value for value in values if math.isfinite(value)]
    if not finite:
        return None
    return min(finite)


class LidarSafetyNode(Node):
    def __init__(self) -> None:
        super().__init__('lidar_safety_node')
        self.declare_parameter('scan_topic', '/uav/lidar/scan')
        self.declare_parameter('safety_topic', '/uav/lidar_safety')
        self.declare_parameter('cmd_topic', '/uav/lidar_avoidance_cmd')
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('front_sector_deg', 70.0)
        self.declare_parameter('side_sector_deg', 70.0)
        self.declare_parameter('stop_distance_m', 0.70)
        self.declare_parameter('slow_distance_m', 1.20)
        self.declare_parameter('min_valid_range_m', 0.08)
        self.declare_parameter('max_valid_range_m', 8.0)
        self.declare_parameter('scan_timeout_sec', 0.5)
        self.declare_parameter('slow_forward_mps', 0.12)
        self.declare_parameter('avoid_lateral_mps', 0.15)
        self.declare_parameter('avoid_yaw_rate_radps', 0.25)
        self.declare_parameter('forward_when_clear_mps', 0.0)

        self._latest_scan: Optional[LaserScan] = None
        self._scan_sub = self.create_subscription(
            LaserScan,
            self.get_parameter('scan_topic').get_parameter_value().string_value,
            self._on_scan,
            10,
        )
        self._safety_pub = self.create_publisher(
            HealthReport,
            self.get_parameter('safety_topic').get_parameter_value().string_value,
            10,
        )
        self._cmd_pub = self.create_publisher(
            Twist,
            self.get_parameter('cmd_topic').get_parameter_value().string_value,
            10,
        )
        rate = self.get_parameter('publish_rate_hz').get_parameter_value().double_value
        self.create_timer(1.0 / max(rate, 0.1), self._publish)

    def _on_scan(self, msg: LaserScan) -> None:
        self._latest_scan = msg

    def _publish(self) -> None:
        report = HealthReport()
        report.header.stamp = self.get_clock().now().to_msg()
        cmd = Twist()

        if self._latest_scan is None:
            report.level = 'ERROR'
            report.ready = False
            report.blockers = ['scan_missing']
            report.summary = '2D lidar scan unavailable'
            self._safety_pub.publish(report)
            self._cmd_pub.publish(cmd)
            return

        age_sec = self._scan_age_sec(self._latest_scan)
        timeout = self.get_parameter('scan_timeout_sec').get_parameter_value().double_value
        if age_sec > timeout:
            report.level = 'ERROR'
            report.ready = False
            report.blockers = [f'scan_stale:{age_sec:.2f}s']
            report.summary = f'2D lidar scan stale age={age_sec:.2f}s'
            self._safety_pub.publish(report)
            self._cmd_pub.publish(cmd)
            return

        sectors = self._sector_ranges(self._latest_scan)
        front = sectors['front']
        left = sectors['left']
        right = sectors['right']
        stop_distance = self.get_parameter('stop_distance_m').get_parameter_value().double_value
        slow_distance = self.get_parameter('slow_distance_m').get_parameter_value().double_value

        warnings = []
        blockers = []
        state = 'CLEAR'
        report.ready = True
        report.level = 'OK'
        cmd.linear.x = self.get_parameter('forward_when_clear_mps').get_parameter_value().double_value

        if front is None:
            report.ready = False
            report.level = 'ERROR'
            blockers.append('front_sector_no_valid_ranges')
            state = 'SCAN_INVALID'
            cmd.linear.x = 0.0
        elif front <= stop_distance:
            report.ready = False
            report.level = 'ERROR'
            blockers.append(f'front_obstacle_stop:{front:.2f}m')
            state = 'STOP'
            cmd.linear.x = 0.0
            self._set_avoidance_direction(cmd, left, right)
        elif front <= slow_distance:
            report.level = 'WARN'
            warnings.append(f'front_obstacle_slow:{front:.2f}m')
            state = 'SLOW'
            cmd.linear.x = self.get_parameter('slow_forward_mps').get_parameter_value().double_value
            self._set_avoidance_direction(cmd, left, right, only_if_blocked=True)

        report.blockers = blockers
        report.warnings = warnings
        report.summary = (
            f'state={state} '
            f'front={self._fmt(front)} left={self._fmt(left)} right={self._fmt(right)} '
            f'age={age_sec:.2f}s'
        )
        self._safety_pub.publish(report)
        self._cmd_pub.publish(cmd)

    def _scan_age_sec(self, scan: LaserScan) -> float:
        now = self.get_clock().now()
        stamp = rclpy.time.Time.from_msg(scan.header.stamp)
        return max(0.0, (now - stamp).nanoseconds / 1e9)

    def _sector_ranges(self, scan: LaserScan) -> dict[str, Optional[float]]:
        front_half = math.radians(self.get_parameter('front_sector_deg').get_parameter_value().double_value / 2.0)
        side_half = math.radians(self.get_parameter('side_sector_deg').get_parameter_value().double_value / 2.0)
        min_valid = self.get_parameter('min_valid_range_m').get_parameter_value().double_value
        max_valid = self.get_parameter('max_valid_range_m').get_parameter_value().double_value

        front_values = []
        left_values = []
        right_values = []
        angle = scan.angle_min
        for value in scan.ranges:
            if math.isfinite(value) and min_valid <= value <= min(scan.range_max, max_valid):
                if angle_in_sector(angle, 0.0, front_half):
                    front_values.append(value)
                if angle_in_sector(angle, math.pi / 2.0, side_half):
                    left_values.append(value)
                if angle_in_sector(angle, -math.pi / 2.0, side_half):
                    right_values.append(value)
            angle += scan.angle_increment

        return {
            'front': finite_min(front_values),
            'left': finite_min(left_values),
            'right': finite_min(right_values),
        }

    def _set_avoidance_direction(
        self,
        cmd: Twist,
        left: Optional[float],
        right: Optional[float],
        only_if_blocked: bool = False,
    ) -> None:
        if only_if_blocked and left is not None and right is not None:
            side_limit = self.get_parameter('slow_distance_m').get_parameter_value().double_value
            if left > side_limit and right > side_limit:
                return

        lateral = self.get_parameter('avoid_lateral_mps').get_parameter_value().double_value
        yaw_rate = self.get_parameter('avoid_yaw_rate_radps').get_parameter_value().double_value
        left_score = -1.0 if left is None else left
        right_score = -1.0 if right is None else right
        if left_score >= right_score:
            cmd.linear.y = lateral
            cmd.angular.z = yaw_rate
        else:
            cmd.linear.y = -lateral
            cmd.angular.z = -yaw_rate

    @staticmethod
    def _fmt(value: Optional[float]) -> str:
        if value is None:
            return 'nan'
        return f'{value:.2f}m'


def main() -> None:
    rclpy.init()
    node = LidarSafetyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
