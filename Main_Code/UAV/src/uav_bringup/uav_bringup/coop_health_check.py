import argparse
import sys
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional


@dataclass(frozen=True)
class TopicSpec:
    name: str
    type_name: str
    msg_type: Any
    required: bool = True


@dataclass(frozen=True)
class TfSpec:
    target_frame: str
    source_frame: str
    label: str
    required: bool = True


def _clean_frame(frame_id: Optional[str]) -> str:
    return str(frame_id or '').strip().lstrip('/')


def _format_pose(pose) -> str:
    position = pose.position
    return f'pos=({position.x:.2f},{position.y:.2f},{position.z:.2f})'


def _message_summary(msg: Any) -> str:
    header = getattr(msg, 'header', None)
    parts: List[str] = []
    if header is not None:
        frame_id = _clean_frame(getattr(header, 'frame_id', ''))
        if frame_id:
            parts.append(f'frame={frame_id}')

    if hasattr(msg, 'height') and hasattr(msg, 'width') and hasattr(msg, 'encoding'):
        parts.append(f'{msg.width}x{msg.height}')
        parts.append(f'enc={msg.encoding}')
    if hasattr(msg, 'k') and len(msg.k) >= 6:
        parts.append(f'fx={float(msg.k[0]):.1f}')
        parts.append(f'fy={float(msg.k[4]):.1f}')
    if hasattr(msg, 'child_frame_id'):
        child_frame = _clean_frame(msg.child_frame_id)
        if child_frame:
            parts.append(f'child={child_frame}')
    if hasattr(msg, 'detections'):
        parts.append(f'detections={len(msg.detections)}')
    if hasattr(msg, 'markers'):
        parts.append(f'markers={len(msg.markers)}')
    if hasattr(msg, 'pose'):
        pose_value = msg.pose.pose if hasattr(msg.pose, 'pose') else msg.pose
        if hasattr(pose_value, 'position'):
            parts.append(_format_pose(pose_value))
    if hasattr(msg, 'valid'):
        parts.append(f'valid={msg.valid}')
    if hasattr(msg, 'state'):
        parts.append(f'state={msg.state}')
    if hasattr(msg, 'reason'):
        parts.append(f'reason={msg.reason}')

    return ', '.join(parts) if parts else msg.__class__.__name__


class CoopHealthRunner:
    def __init__(self, node, topic_specs: List[TopicSpec], tf_buffer, args) -> None:
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        self.node = node
        self.topic_specs = topic_specs
        self.tf_buffer = tf_buffer
        self.timeout_sec = float(args.timeout_sec)
        self.tf_timeout_sec = float(args.tf_timeout_sec)
        self.skip_tf = bool(args.skip_tf)
        self.seen: Dict[str, str] = {}
        self.frames: Dict[str, str] = {}
        self.subscriptions = []

        qos = QoSProfile(depth=20)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE

        for spec in topic_specs:
            self.subscriptions.append(
                self.node.create_subscription(
                    spec.msg_type,
                    spec.name,
                    self._make_callback(spec),
                    qos,
                )
            )

    def _make_callback(self, spec: TopicSpec):
        def _callback(msg) -> None:
            self.seen[spec.name] = _message_summary(msg)
            header = getattr(msg, 'header', None)
            if header is not None:
                frame_id = _clean_frame(getattr(header, 'frame_id', ''))
                if frame_id:
                    self.frames[spec.name] = frame_id

        return _callback

    def wait_for_messages(self) -> None:
        import rclpy

        started = time.monotonic()
        deadline = started + self.timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if time.monotonic() - started >= 1.0 and self._all_required_topics_seen():
                break

    def print_topic_report(self) -> bool:
        discovered = dict(self.node.get_topic_names_and_types())
        ok = True

        print('== Topics ==')
        for spec in self.topic_specs:
            publishers = self.node.get_publishers_info_by_topic(spec.name)
            discovered_types = discovered.get(spec.name, [])
            type_ok = spec.type_name in discovered_types if discovered_types else False
            seen_summary = self.seen.get(spec.name)

            if seen_summary:
                status = 'OK'
            elif publishers:
                status = 'NO_MSG'
            else:
                status = 'MISSING'

            if spec.required and status != 'OK':
                ok = False
            if spec.required and discovered_types and not type_ok:
                ok = False

            type_text = ','.join(discovered_types) if discovered_types else 'none'
            required_text = 'required' if spec.required else 'optional'
            print(
                f'[{status}] {spec.name} ({required_text}) '
                f'pubs={len(publishers)} types={type_text} last={seen_summary or "-"}'
            )

        return ok

    def print_tf_report(self) -> bool:
        if self.skip_tf:
            print('== TF ==')
            print('[SKIP] TF checks disabled')
            return True

        tf_specs = [
            TfSpec('uav_map', 'uav/odom', 'uav_map <- uav/odom'),
            TfSpec('uav/odom', 'uav/base_link', 'uav/odom <- uav/base_link'),
            TfSpec('uav/base_link', 'camera_link', 'uav/base_link <- camera_link', required=False),
            TfSpec('uav/base_link', 'color_optical_frame', 'uav/base_link <- color_optical_frame', required=False),
        ]

        for topic in (
            '/camera/color/image_raw',
            '/camera/depth/image_raw',
            '/camera/depth/camera_info',
            '/yolo/detections',
        ):
            frame_id = self.frames.get(topic)
            if frame_id and frame_id != 'uav_map':
                tf_specs.append(TfSpec('uav_map', frame_id, f'uav_map <- observed frame from {topic}'))

        print('== TF ==')
        ok = True
        for spec in tf_specs:
            passed, reason = self._check_transform(spec.target_frame, spec.source_frame)
            status = 'OK' if passed else 'MISSING'
            required_text = 'required' if spec.required else 'optional'
            if spec.required and not passed:
                ok = False
            print(f'[{status}] {spec.label} ({required_text}) {reason}')
        return ok

    def _check_transform(self, target_frame: str, source_frame: str):
        import rclpy
        from rclpy.duration import Duration
        from rclpy.time import Time

        target = _clean_frame(target_frame)
        source = _clean_frame(source_frame)
        if not target or not source:
            return False, 'empty frame'
        if target == source:
            return True, 'same frame'

        per_lookup_timeout = min(max(self.tf_timeout_sec, 0.1), 0.5)
        timeout = Duration(nanoseconds=int(per_lookup_timeout * 1e9))
        deadline = time.monotonic() + max(self.timeout_sec, per_lookup_timeout)
        last_error = ''
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            try:
                transform = self.tf_buffer.lookup_transform(target, source, Time(), timeout=timeout)
                break
            except Exception as exc:  # noqa: BLE001 - tf2 exposes several concrete exception classes.
                last_error = str(exc)
        else:
            return False, last_error

        translation = transform.transform.translation
        return True, f't=({translation.x:.2f},{translation.y:.2f},{translation.z:.2f})'

    def _all_required_topics_seen(self) -> bool:
        return all((not spec.required) or spec.name in self.seen for spec in self.topic_specs)


def build_topic_specs():
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Image
    from uav_interfaces.msg import AlignmentStatus, ProjectedTarget
    from vision_msgs.msg import Detection2DArray
    from visualization_msgs.msg import MarkerArray

    return [
        TopicSpec('/camera/color/image_raw', 'sensor_msgs/msg/Image', Image),
        TopicSpec('/camera/depth/image_raw', 'sensor_msgs/msg/Image', Image),
        TopicSpec('/camera/depth/camera_info', 'sensor_msgs/msg/CameraInfo', CameraInfo),
        TopicSpec('/camera/odom/sample', 'nav_msgs/msg/Odometry', Odometry),
        TopicSpec('/uav/odom', 'nav_msgs/msg/Odometry', Odometry),
        TopicSpec('/uav/shared/alignment_status', 'uav_interfaces/msg/AlignmentStatus', AlignmentStatus),
        TopicSpec('/uav/shared/uav_pose', 'geometry_msgs/msg/PoseStamped', PoseStamped),
        TopicSpec('/yolo/detections', 'vision_msgs/msg/Detection2DArray', Detection2DArray),
        TopicSpec('/yolo/image_annotated', 'sensor_msgs/msg/Image', Image, required=False),
        TopicSpec('/uav/shared/projected_target', 'uav_interfaces/msg/ProjectedTarget', ProjectedTarget),
        TopicSpec('/uav/shared/target_pose', 'geometry_msgs/msg/PoseStamped', PoseStamped, required=False),
        TopicSpec('/uav/shared/rviz_markers', 'visualization_msgs/msg/MarkerArray', MarkerArray, required=False),
        TopicSpec('/uav/visualization_marker_array', 'visualization_msgs/msg/MarkerArray', MarkerArray, required=False),
    ]


def parse_args(argv: Optional[List[str]] = None):
    parser = argparse.ArgumentParser(
        description='Check the Astra + T265 + YOLO + coordination_manager ROS graph.'
    )
    parser.add_argument('--timeout-sec', type=float, default=8.0)
    parser.add_argument('--tf-timeout-sec', type=float, default=0.5)
    parser.add_argument('--skip-tf', action='store_true')
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    import rclpy
    import tf2_ros
    from rclpy.node import Node

    args = parse_args(argv)
    rclpy.init()
    node = Node('uav_coop_health_check')
    tf_buffer = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buffer, node)
    _ = tf_listener

    try:
        runner = CoopHealthRunner(node, build_topic_specs(), tf_buffer, args)
        runner.wait_for_messages()
        topics_ok = runner.print_topic_report()
        tf_ok = runner.print_tf_report()
        ok = topics_ok and tf_ok
        print(f'== Result ==\nCOOP_HEALTH_CHECK {"PASS" if ok else "FAIL"}')
        return 0 if ok else 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
