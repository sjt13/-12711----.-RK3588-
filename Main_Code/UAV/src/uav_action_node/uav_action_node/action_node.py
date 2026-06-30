import json
import math
import threading
import time
from typing import Any, Dict, Optional

import rclpy
from mavros_msgs.msg import GlobalPositionTarget
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from uav_interfaces.srv import RequestAction


SUPPORTED_ACTIONS = {'arm', 'disarm', 'hold', 'rtl', 'land', 'takeoff', 'status', 'goto_gps'}
ACTION_TO_MODE = {
    'hold': 'AUTO.LOITER',
    'rtl': 'AUTO.RTL',
    'land': 'AUTO.LAND',
}


def _haversine_distance_m(*, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    radius_m = 6371000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return radius_m * c


def evaluate_navigation_status_from_fix(*, fix: Optional[NavSatFix], target_lat: float, target_lon: float, threshold_m: float) -> tuple[str, str]:
    if fix is None:
        return 'NAV_UNKNOWN', 'unknown'
    distance_m = _haversine_distance_m(
        lat1=float(fix.latitude),
        lon1=float(fix.longitude),
        lat2=target_lat,
        lon2=target_lon,
    )
    status = 'NAV_REACHED' if distance_m <= threshold_m else 'NAV_PENDING'
    return status, f'{distance_m:.1f}'


class UavActionNode(Node):
    def __init__(self) -> None:
        super().__init__('uav_action_node')
        self.declare_parameter('action_backend', 'mavros')
        self.declare_parameter('arming_service', '/mavros/cmd/arming')
        self.declare_parameter('set_mode_service', '/mavros/set_mode')
        self.declare_parameter('takeoff_service', '/mavros/cmd/takeoff')
        self.declare_parameter('default_takeoff_altitude_m', 3.0)
        self.declare_parameter('global_fix_topic', '/mavros/global_position/global')
        self.declare_parameter('goto_reached_threshold_m', 3.0)
        self._cb_group = ReentrantCallbackGroup()

        self._arming_client = self.create_client(
            CommandBool,
            self.get_parameter('arming_service').get_parameter_value().string_value,
            callback_group=self._cb_group,
        )
        self._set_mode_client = self.create_client(
            SetMode,
            self.get_parameter('set_mode_service').get_parameter_value().string_value,
            callback_group=self._cb_group,
        )
        self._takeoff_client = self.create_client(
            CommandTOL,
            self.get_parameter('takeoff_service').get_parameter_value().string_value,
            callback_group=self._cb_group,
        )
        self._global_setpoint_pub = self.create_publisher(
            GlobalPositionTarget,
            '/mavros/setpoint_raw/global',
            10,
        )
        sensor_qos = QoSProfile(depth=10)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        sensor_qos.history = HistoryPolicy.KEEP_LAST
        self._latest_global_fix: Optional[NavSatFix] = None
        self._global_fix_sub = self.create_subscription(
            NavSatFix,
            self.get_parameter('global_fix_topic').get_parameter_value().string_value,
            self._on_global_fix,
            sensor_qos,
        )
        self.srv = self.create_service(
            RequestAction,
            '/uav/request_action',
            self.handle_action,
            callback_group=self._cb_group,
        )

    def handle_action(self, request: RequestAction.Request, response: RequestAction.Response):
        action_name = request.action_name.strip().lower()
        if action_name not in SUPPORTED_ACTIONS:
            response.ok = False
            response.reason = 'UNSUPPORTED_ACTION'
            response.blockers = [f'unsupported action={request.action_name}']
            response.summary = '仅允许 arm/disarm/hold/rtl/land/takeoff/status/goto_gps。'
            return response

        backend = self.get_parameter('action_backend').get_parameter_value().string_value
        params = self._parse_params(request.params_json)

        if request.dry_run:
            response.ok = True
            response.reason = 'DRY_RUN_READY'
            response.blockers = []
            response.summary = f'dry-run accepted: action={action_name}, backend={backend}, params={params}'
            return response

        if backend != 'mavros':
            response.ok = False
            response.reason = 'UNSUPPORTED_BACKEND'
            response.blockers = [f'unsupported backend={backend}']
            response.summary = '当前只接 MAVROS backend。'
            return response

        if action_name == 'status':
            response.ok = True
            response.reason = 'STATUS_PATH_READY'
            response.blockers = []
            response.summary = '状态查询路径已建立，请读取 /uav/state。'
            return response

        try:
            if action_name == 'arm':
                return self._handle_arming(True, response)
            if action_name == 'disarm':
                return self._handle_arming(False, response)
            if action_name in ACTION_TO_MODE:
                return self._handle_mode_change(ACTION_TO_MODE[action_name], action_name, response)
            if action_name == 'goto_gps':
                return self._handle_goto_gps(params, response)
        except Exception as exc:
            response.ok = False
            response.reason = 'ACTION_EXCEPTION'
            response.blockers = [str(exc)]
            response.summary = f'action={action_name} 执行异常。'
            return response

        response.ok = False
        response.reason = 'NOT_IMPLEMENTED'
        response.blockers = [f'action={action_name} not implemented']
        response.summary = '动作尚未实现。'
        return response

    def _parse_params(self, text: str) -> Dict[str, Any]:
        raw = (text or '').strip()
        if not raw:
            return {}
        try:
            data = json.loads(raw)
            return data if isinstance(data, dict) else {'value': data}
        except json.JSONDecodeError:
            return {'raw': raw}

    def _handle_arming(self, arm: bool, response: RequestAction.Response):
        if not self._arming_client.wait_for_service(timeout_sec=2.0):
            response.ok = False
            response.reason = 'SERVICE_UNAVAILABLE'
            response.blockers = ['/mavros/cmd/arming unavailable']
            response.summary = 'arming service 未就绪。'
            return response

        req = CommandBool.Request()
        req.value = arm
        result = self._wait_for_future(self._arming_client.call_async(req), timeout_sec=8.0)
        if result is None:
            response.ok = False
            response.reason = 'SERVICE_TIMEOUT'
            response.blockers = ['/mavros/cmd/arming timeout']
            response.summary = 'arming service 超时。'
            return response

        response.ok = bool(result.success)
        response.reason = 'ACTION_SENT' if result.success else f'MAV_RESULT_{result.result}'
        response.blockers = [] if result.success else [f'arming result={result.result}']
        response.summary = f"{'arm' if arm else 'disarm'} {'accepted' if result.success else 'rejected'} by mavros"
        return response

    def _handle_mode_change(self, mode: str, action_name: str, response: RequestAction.Response):
        if not self._set_mode_client.wait_for_service(timeout_sec=2.0):
            response.ok = False
            response.reason = 'SERVICE_UNAVAILABLE'
            response.blockers = ['/mavros/set_mode unavailable']
            response.summary = 'set_mode service 未就绪。'
            return response

        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = mode
        result = self._wait_for_future(self._set_mode_client.call_async(req), timeout_sec=8.0)
        if result is None:
            response.ok = False
            response.reason = 'SERVICE_TIMEOUT'
            response.blockers = ['/mavros/set_mode timeout']
            response.summary = 'set_mode service 超时。'
            return response

        accepted = 'accepted' if result.mode_sent else 'rejected'
        response.ok = bool(result.mode_sent)
        response.reason = 'ACTION_SENT' if result.mode_sent else 'MODE_REJECTED'
        response.blockers = [] if result.mode_sent else [f'mode change rejected: {mode}']
        response.summary = f'{action_name} -> {mode} {accepted} by mavros'
        return response

    def _handle_takeoff(self, params: Dict[str, Any], response: RequestAction.Response):
        if not self._takeoff_client.wait_for_service(timeout_sec=2.0):
            response.ok = False
            response.reason = 'SERVICE_UNAVAILABLE'
            response.blockers = ['/mavros/cmd/takeoff unavailable']
            response.summary = 'takeoff service 未就绪。'
            return response

        altitude_default = self.get_parameter('default_takeoff_altitude_m').get_parameter_value().double_value
        req = CommandTOL.Request()
        req.min_pitch = float(params.get('min_pitch', 0.0))
        req.yaw = float(params.get('yaw', 0.0))
        req.latitude = float(params.get('latitude', 0.0))
        req.longitude = float(params.get('longitude', 0.0))
        req.altitude = float(params.get('altitude_m', altitude_default))
        result = self._wait_for_future(self._takeoff_client.call_async(req), timeout_sec=8.0)
        if result is None:
            response.ok = False
            response.reason = 'SERVICE_TIMEOUT'
            response.blockers = ['/mavros/cmd/takeoff timeout']
            response.summary = 'takeoff service 超时。'
            return response

        response.ok = bool(result.success)
        response.reason = 'ACTION_SENT' if result.success else f'MAV_RESULT_{result.result}'
        response.blockers = [] if result.success else [f'takeoff result={result.result}']
        response.summary = f"takeoff altitude={req.altitude}m {'accepted' if result.success else 'rejected'} by mavros"
        return response

    def _handle_goto_gps(self, params: Dict[str, Any], response: RequestAction.Response):
        latitude = params.get('latitude')
        longitude = params.get('longitude')
        altitude = params.get('altitude_m', self.get_parameter('default_takeoff_altitude_m').get_parameter_value().double_value)
        if latitude is None or longitude is None:
            response.ok = False
            response.reason = 'INVALID_PARAMS'
            response.blockers = ['latitude/longitude required']
            response.summary = 'goto_gps 缺少经纬度参数。'
            return response

        duration_sec = float(params.get('duration_sec', 1.0))
        interval_sec = float(params.get('interval_sec', 0.1))
        repeats = max(1, int(duration_sec / interval_sec))
        published = self._publish_global_setpoint_stream(
            latitude=float(latitude),
            longitude=float(longitude),
            altitude=float(altitude),
            repeats=repeats,
            interval_sec=interval_sec,
        )
        nav_status, distance_text = self._evaluate_navigation_status(
            target_lat=float(latitude),
            target_lon=float(longitude),
        )
        response.ok = True
        response.reason = 'NAV_SETPOINT_STREAMING'
        response.blockers = []
        response.summary = (
            f'goto_gps setpoint streaming started: '
            f'lat={float(latitude)}, lon={float(longitude)}, alt={float(altitude)}, '
            f'published={published}, duration={duration_sec:.1f}s, '
            f'nav_status={nav_status}, distance_m={distance_text}'
        )
        return response

    def _on_global_fix(self, msg: NavSatFix) -> None:
        self._latest_global_fix = msg

    def _evaluate_navigation_status(self, *, target_lat: float, target_lon: float) -> tuple[str, str]:
        threshold_m = self.get_parameter('goto_reached_threshold_m').get_parameter_value().double_value
        return evaluate_navigation_status_from_fix(
            fix=self._latest_global_fix,
            target_lat=target_lat,
            target_lon=target_lon,
            threshold_m=threshold_m,
        )

    def _publish_global_setpoint_stream(self, *, latitude: float, longitude: float, altitude: float, repeats: int, interval_sec: float) -> int:
        published = 0
        for _ in range(repeats):
            msg = GlobalPositionTarget()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
            msg.type_mask = (
                GlobalPositionTarget.IGNORE_VX
                | GlobalPositionTarget.IGNORE_VY
                | GlobalPositionTarget.IGNORE_VZ
                | GlobalPositionTarget.IGNORE_AFX
                | GlobalPositionTarget.IGNORE_AFY
                | GlobalPositionTarget.IGNORE_AFZ
                | GlobalPositionTarget.IGNORE_YAW
                | GlobalPositionTarget.IGNORE_YAW_RATE
            )
            msg.latitude = latitude
            msg.longitude = longitude
            msg.altitude = float(altitude)
            self._global_setpoint_pub.publish(msg)
            published += 1
            time.sleep(interval_sec)
        return published

    def _wait_for_future(self, future, timeout_sec: float):
        done_event = threading.Event()

        def _mark_done(_future):
            done_event.set()

        future.add_done_callback(_mark_done)
        finished = done_event.wait(timeout_sec)
        if not finished or not future.done():
            return None
        return future.result()


def main() -> None:
    rclpy.init()
    node = UavActionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
