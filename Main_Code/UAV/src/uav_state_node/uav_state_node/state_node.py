import math
from typing import Optional

import rclpy
from mavros_msgs.msg import GPSRAW, State
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import BatteryState, NavSatFix
from uav_interfaces.msg import VehicleState


class UavStateNode(Node):
    def __init__(self) -> None:
        super().__init__('uav_state_node')
        self.declare_parameter('autopilot_name', 'PX4')
        self.declare_parameter('vehicle_type', 'QUADROTOR')
        self.declare_parameter('publish_rate_hz', 1.0)
        self.declare_parameter('state_topic', '/mavros/state')
        self.declare_parameter('battery_topic', '/mavros/battery')
        self.declare_parameter('global_fix_topic', '/mavros/global_position/global')
        self.declare_parameter('gps_raw_topic', '/mavros/gpsstatus/gps1/raw')
        self.declare_parameter('gps_required_for_ready', False)

        self.publisher_ = self.create_publisher(VehicleState, '/uav/state', 10)
        reliable_qos = QoSProfile(depth=10)
        reliable_qos.reliability = ReliabilityPolicy.RELIABLE
        reliable_qos.history = HistoryPolicy.KEEP_LAST
        sensor_qos = QoSProfile(depth=10)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        sensor_qos.history = HistoryPolicy.KEEP_LAST
        self._mavros_state: Optional[State] = None
        self._battery_state: Optional[BatteryState] = None
        self._navsat_fix: Optional[NavSatFix] = None
        self._gps_raw: Optional[GPSRAW] = None

        self.create_subscription(
            State,
            self.get_parameter('state_topic').get_parameter_value().string_value,
            self._on_state,
            reliable_qos,
        )
        self.create_subscription(
            BatteryState,
            self.get_parameter('battery_topic').get_parameter_value().string_value,
            self._on_battery,
            sensor_qos,
        )
        self.create_subscription(
            NavSatFix,
            self.get_parameter('global_fix_topic').get_parameter_value().string_value,
            self._on_fix,
            sensor_qos,
        )
        self.create_subscription(
            GPSRAW,
            self.get_parameter('gps_raw_topic').get_parameter_value().string_value,
            self._on_gps_raw,
            reliable_qos,
        )

        publish_rate_hz = self.get_parameter('publish_rate_hz').get_parameter_value().double_value
        self.timer = self.create_timer(max(0.1, 1.0 / publish_rate_hz), self.publish_state)

    def _on_state(self, msg: State) -> None:
        self._mavros_state = msg

    def _on_battery(self, msg: BatteryState) -> None:
        self._battery_state = msg

    def _on_fix(self, msg: NavSatFix) -> None:
        self._navsat_fix = msg

    def _on_gps_raw(self, msg: GPSRAW) -> None:
        self._gps_raw = msg

    def publish_state(self) -> None:
        msg = VehicleState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.autopilot = self.get_parameter('autopilot_name').get_parameter_value().string_value
        msg.vehicle_type = self.get_parameter('vehicle_type').get_parameter_value().string_value

        blockers = []
        warnings = []

        if self._mavros_state is None:
            msg.connected = False
            msg.armed = False
            msg.mode = 'UNKNOWN'
            msg.system_status = 'NO_HEARTBEAT'
            blockers.append('mavros state unavailable')
        else:
            msg.connected = self._mavros_state.connected
            msg.armed = self._mavros_state.armed
            msg.mode = self._mavros_state.mode or 'UNKNOWN'
            msg.system_status = str(self._mavros_state.system_status)
            if not self._mavros_state.connected:
                blockers.append('flight controller not connected')

        if self._battery_state is None:
            msg.battery_remaining_pct = 0.0
            msg.battery_remaining_reliable = False
            msg.battery_voltage_v = 0.0
            warnings.append('battery topic unavailable')
        else:
            percentage = self._battery_state.percentage
            valid_percentage = not math.isnan(percentage) and percentage >= 0.0
            msg.battery_remaining_pct = float(percentage * 100.0) if valid_percentage else 0.0
            msg.battery_remaining_reliable = valid_percentage
            msg.battery_voltage_v = float(self._battery_state.voltage)
            if valid_percentage and msg.battery_remaining_pct < 15.0:
                blockers.append('battery below 15%')
            if not valid_percentage:
                warnings.append('battery percentage unreliable')

        if self._navsat_fix is None:
            msg.has_gps = False
            msg.has_global_position = False
            warnings.append('global fix topic unavailable')
        else:
            msg.has_gps = self._navsat_fix.status.status >= 0
            msg.has_global_position = (
                msg.has_gps
                and not math.isnan(self._navsat_fix.latitude)
                and not math.isnan(self._navsat_fix.longitude)
            )
            if not msg.has_global_position:
                warnings.append('global position not ready')

        if self._gps_raw is None:
            warnings.append('gps raw topic unavailable')
        elif (
            self.get_parameter('gps_required_for_ready').get_parameter_value().bool_value
            and self._gps_raw.fix_type < GPSRAW.GPS_FIX_TYPE_3D_FIX
        ):
            blockers.append('gps fix below 3d')
        elif self._gps_raw.fix_type < GPSRAW.GPS_FIX_TYPE_3D_FIX:
            warnings.append('gps fix below 3d')

        msg.blockers = list(dict.fromkeys(blockers))
        msg.warnings = list(dict.fromkeys(warnings))
        self.publisher_.publish(msg)


def main() -> None:
    rclpy.init()
    node = UavStateNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
