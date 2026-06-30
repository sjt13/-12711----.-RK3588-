import math
import re
import time
from collections import deque
from typing import Optional, Tuple

import numpy as np
from rclpy.qos import qos_profile_sensor_data


def normalize_depth_m(depth_value, encoding: str) -> float:
    """Return a single depth sample in meters."""
    if depth_value is None:
        return math.nan

    value = float(depth_value)
    if not math.isfinite(value) or value <= 0.0:
        return math.nan

    normalized_encoding = (encoding or '').upper()
    if normalized_encoding in ('16UC1', 'MONO16', 'Y10', 'Y11', 'Y12', 'Y16', 'Z16'):
        return value * 0.001
    if normalized_encoding.endswith('UC1'):
        return value * 0.001
    return value


def stamp_to_nanoseconds(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def pixel_to_camera_point(
    u: float,
    v: float,
    depth_m: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> Tuple[float, float, float]:
    """Project an image pixel into an optical-frame 3D point."""
    if depth_m <= 0.0 or not math.isfinite(depth_m):
        raise ValueError('depth_m must be finite and positive')
    if fx == 0.0 or fy == 0.0:
        raise ValueError('camera intrinsics fx/fy must be non-zero')

    x = (float(u) - cx) * depth_m / fx
    y = (float(v) - cy) * depth_m / fy
    return x, y, depth_m


def select_depth_from_window(
    depth_image,
    u: float,
    v: float,
    window_radius: int,
    encoding: str,
) -> float:
    """Use the median valid depth near the bbox center to avoid single-pixel holes."""
    if depth_image is None:
        return math.nan

    height, width = depth_image.shape[:2]
    center_u = int(round(u))
    center_v = int(round(v))
    if center_u < 0 or center_v < 0 or center_u >= width or center_v >= height:
        return math.nan

    radius = max(int(window_radius), 0)
    u0 = max(center_u - radius, 0)
    u1 = min(center_u + radius + 1, width)
    v0 = max(center_v - radius, 0)
    v1 = min(center_v + radius + 1, height)

    window = np.asarray(depth_image[v0:v1, u0:u1]).reshape(-1)
    depths = [normalize_depth_m(value, encoding) for value in window]
    valid_depths = [value for value in depths if math.isfinite(value) and value > 0.0]
    if not valid_depths:
        return math.nan
    return float(np.median(valid_depths))


def select_depth_for_detection(
    depth_image,
    u: float,
    v: float,
    bbox_size_x: float,
    bbox_size_y: float,
    center_window_radius: int,
    encoding: str,
) -> float:
    """Prefer center depth, then use a wider inner-bbox sample when it is a hole."""
    center_depth = select_depth_from_window(
        depth_image, u, v, center_window_radius, encoding
    )
    if math.isfinite(center_depth):
        return center_depth

    bbox_radius = int(round(min(abs(float(bbox_size_x)), abs(float(bbox_size_y))) * 0.25))
    fallback_radius = max(int(center_window_radius) * 3, 4, min(bbox_radius, 30))
    return select_depth_from_window(depth_image, u, v, fallback_radius, encoding)


def image_msg_to_depth_array(msg):
    encoding = (msg.encoding or '').upper()
    dtype = np.float32
    if encoding in ('16UC1', 'MONO16', 'Y10', 'Y11', 'Y12', 'Y16', 'Z16') or encoding.endswith('UC1'):
        dtype = np.uint16

    channels = 1
    if encoding.endswith('C3'):
        channels = 3
    elif encoding.endswith('C4'):
        channels = 4

    itemsize = np.dtype(dtype).itemsize
    if msg.height <= 0 or msg.width <= 0 or msg.step <= 0:
        raise ValueError('invalid depth image dimensions')

    row_values = msg.step // itemsize
    expected_values = int(msg.height) * row_values
    data = np.frombuffer(msg.data, dtype=dtype, count=expected_values)
    if msg.is_bigendian and data.dtype.byteorder in ('<', '='):
        data = data.byteswap().newbyteorder()
    image = data.reshape((int(msg.height), row_values))
    used_values = int(msg.width) * channels
    image = image[:, :used_values]
    if channels > 1:
        image = image.reshape((int(msg.height), int(msg.width), channels))
    return image


def detection_score(detection) -> float:
    if not getattr(detection, 'results', None):
        return 0.0
    return float(detection.results[0].hypothesis.score)


def detection_label(detection) -> str:
    if not getattr(detection, 'results', None):
        return ''
    return str(detection.results[0].hypothesis.class_id or '')


def marker_namespace(label: str) -> str:
    cleaned = re.sub(r'[^A-Za-z0-9_]+', '_', label.strip().lower())
    return f'multi_target_{cleaned or "unknown"}'


def label_color(label: str):
    palette = [
        (1.00, 0.25, 0.18),
        (0.18, 0.70, 1.00),
        (0.25, 0.95, 0.45),
        (1.00, 0.78, 0.12),
        (0.78, 0.42, 1.00),
        (0.10, 0.95, 0.90),
        (1.00, 0.48, 0.12),
    ]
    index = sum(ord(ch) for ch in label) % len(palette)
    return palette[index]


def parse_allowed_classes(value) -> set[str]:
    normalized = str(value or '').strip().lower()
    if normalized in ('', '*', 'all', 'any', 'none', '__all__'):
        return set()
    return {item.strip() for item in str(value or '').split(',') if item.strip()}


def best_detection(detections, allowed_classes: set[str]) -> Optional[object]:
    if detections is None or len(detections) == 0:
        return None
    candidates = []
    for detection in detections:
        if allowed_classes and detection_label(detection) not in allowed_classes:
            continue
        candidates.append(detection)
    if not candidates:
        return None
    return max(candidates, key=detection_score)


def pose_distance_m(a, b) -> float:
    dx = a.pose.position.x - b.pose.position.x
    dy = a.pose.position.y - b.pose.position.y
    dz = a.pose.position.z - b.pose.position.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def target_height_in_range(height_m: float, min_height_m: float, max_height_m: float) -> bool:
    return math.isfinite(height_m) and min_height_m <= height_m <= max_height_m


def candidate_confirmation_reached(count: int, required_count: int) -> bool:
    return count >= max(1, required_count)


def parse_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def main() -> None:
    import rclpy
    import tf2_geometry_msgs
    import tf2_ros
    from geometry_msgs.msg import PointStamped, PoseStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import ColorRGBA
    from uav_interfaces.msg import AlignmentStatus, ProjectedTarget
    from visualization_msgs.msg import Marker, MarkerArray
    from vision_msgs.msg import Detection2DArray, Detection3D, Detection3DArray, ObjectHypothesisWithPose

    class RgbdTargetProjectionNode(Node):
        def __init__(self) -> None:
            super().__init__('rgbd_target_projection_node')
            self.declare_parameter('detections_topic', '/yolo/detections')
            self.declare_parameter('depth_topic', '/camera/depth/image_raw')
            self.declare_parameter('camera_info_topic', '/camera/depth/camera_info')
            self.declare_parameter('alignment_topic', '/uav/shared/alignment_status')
            self.declare_parameter('projected_target_topic', '/uav/shared/projected_target')
            self.declare_parameter('target_frame', 'uav_map')
            self.declare_parameter('camera_frame_id', 'camera_color_optical_frame')
            self.declare_parameter('require_alignment', True)
            self.declare_parameter('depth_window_radius', 2)
            self.declare_parameter('depth_sync_tolerance_sec', 0.25)
            self.declare_parameter('min_score', 0.25)
            self.declare_parameter('allowed_classes', '')
            self.declare_parameter('tf_timeout_sec', 0.2)
            self.declare_parameter('publish_multi_target_markers', True)
            self.declare_parameter('multi_target_marker_topic', '/uav/visualization_marker_array')
            self.declare_parameter('multi_target_detections_topic', '/uav/target_detections')
            self.declare_parameter('multi_target_max_count', 12)
            self.declare_parameter('multi_target_marker_lifetime_sec', 0.0)
            self.declare_parameter('multi_target_hold_last', True)
            self.declare_parameter('multi_target_association_distance_m', 1.5)
            self.declare_parameter('multi_target_one_per_class', False)
            self.declare_parameter('multi_target_position_smoothing_alpha', 0.35)
            self.declare_parameter('multi_target_candidate_distance_m', 0.65)
            self.declare_parameter('multi_target_new_target_min_separation_m', 1.5)
            self.declare_parameter('multi_target_duplicate_same_frame_distance_m', 0.45)
            self.declare_parameter('multi_target_new_target_confirm_count', 1)
            self.declare_parameter('multi_target_merge_distance_m', 0.9)
            self.declare_parameter('multi_target_cleanup_classes', 'red_ball,red_cube')
            self.declare_parameter('projection_max_rate_hz', 5.0)
            self.declare_parameter('target_min_z_m', -3.0)
            self.declare_parameter('target_max_z_m', 3.0)

            self._alignment_valid = False
            self._latest_depth = None
            self._latest_depth_encoding = ''
            self._latest_depth_frame_id = ''
            self._depth_history = deque(maxlen=12)
            self._latest_camera_info = None
            self._last_valid_projected = None
            self._target_frame = self.get_parameter('target_frame').value
            self._camera_frame_id = self.get_parameter('camera_frame_id').value
            self._require_alignment = parse_bool(self.get_parameter('require_alignment').value)
            self._depth_window_radius = int(self.get_parameter('depth_window_radius').value)
            self._depth_sync_tolerance_ns = int(
                max(0.0, float(self.get_parameter('depth_sync_tolerance_sec').value)) * 1e9
            )
            self._min_score = float(self.get_parameter('min_score').value)
            self._allowed_classes = parse_allowed_classes(self.get_parameter('allowed_classes').value)
            self._enable_multi_target_markers = parse_bool(
                self.get_parameter('publish_multi_target_markers').value
            )
            self._multi_target_max_count = max(1, int(self.get_parameter('multi_target_max_count').value))
            self._multi_target_lifetime_sec = max(
                0.0, float(self.get_parameter('multi_target_marker_lifetime_sec').value)
            )
            self._multi_target_hold_last = parse_bool(self.get_parameter('multi_target_hold_last').value)
            self._multi_target_association_distance_m = max(
                0.05, float(self.get_parameter('multi_target_association_distance_m').value)
            )
            self._multi_target_one_per_class = parse_bool(self.get_parameter('multi_target_one_per_class').value)
            self._multi_target_smoothing_alpha = max(
                0.0, min(1.0, float(self.get_parameter('multi_target_position_smoothing_alpha').value))
            )
            self._multi_target_candidate_distance_m = max(
                0.05, float(self.get_parameter('multi_target_candidate_distance_m').value)
            )
            self._multi_target_new_target_min_separation_m = max(
                self._multi_target_candidate_distance_m,
                float(self.get_parameter('multi_target_new_target_min_separation_m').value),
            )
            self._multi_target_duplicate_same_frame_distance_m = max(
                0.05, float(self.get_parameter('multi_target_duplicate_same_frame_distance_m').value)
            )
            self._multi_target_new_target_confirm_count = max(
                1, int(self.get_parameter('multi_target_new_target_confirm_count').value)
            )
            self._multi_target_merge_distance_m = max(
                0.05, float(self.get_parameter('multi_target_merge_distance_m').value)
            )
            self._projection_max_rate_hz = float(self.get_parameter('projection_max_rate_hz').value)
            self._last_projection_time = None
            cleanup_classes = parse_allowed_classes(self.get_parameter('multi_target_cleanup_classes').value)
            self._multi_target_cleanup_namespaces = {marker_namespace(label) for label in cleanup_classes}
            self._target_min_z_m = float(self.get_parameter('target_min_z_m').value)
            self._target_max_z_m = float(self.get_parameter('target_max_z_m').value)
            self._last_multi_marker_keys = set()
            self._cleaned_multi_target_namespaces = set()
            self._known_multi_targets = {}
            self._candidate_multi_targets = {}
            self._next_multi_target_index_by_namespace = {}
            tf_timeout_sec = float(self.get_parameter('tf_timeout_sec').value)
            self._tf_timeout = Duration(nanoseconds=int(tf_timeout_sec * 1e9))

            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

            self._projected_pub = self.create_publisher(
                ProjectedTarget, self.get_parameter('projected_target_topic').value, 10
            )
            self._multi_marker_pub = None
            if self._enable_multi_target_markers:
                self._multi_marker_pub = self.create_publisher(
                    MarkerArray, self.get_parameter('multi_target_marker_topic').value, 10
                )
            self._multi_detections_pub = self.create_publisher(
                Detection3DArray, self.get_parameter('multi_target_detections_topic').value, 10
            )
            self.create_subscription(
                AlignmentStatus,
                self.get_parameter('alignment_topic').value,
                self._on_alignment,
                10,
            )
            self.create_subscription(
                Image,
                self.get_parameter('depth_topic').value,
                self._on_depth,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                CameraInfo,
                self.get_parameter('camera_info_topic').value,
                self._on_camera_info,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                Detection2DArray,
                self.get_parameter('detections_topic').value,
                self._on_detections,
                10,
            )
            self.get_logger().info(
                'rgbd_target_projection_node 已启动: '
                f'detections={self.get_parameter("detections_topic").value}, '
                f'depth={self.get_parameter("depth_topic").value}, '
                f'camera_info={self.get_parameter("camera_info_topic").value}, '
                f'target_frame={self._target_frame}, '
                f'min_score={self._min_score:.3f}, allowed_classes={sorted(self._allowed_classes)}, '
                f'multi_target_markers={self._enable_multi_target_markers}, '
                f'multi_target_detections={self.get_parameter("multi_target_detections_topic").value}, '
                f'multi_target_hold_last={self._multi_target_hold_last}, '
                f'projection_max_rate_hz={self._projection_max_rate_hz:.2f}'
            )

        def _on_alignment(self, msg: AlignmentStatus) -> None:
            self._alignment_valid = msg.valid

        def _on_depth(self, msg: Image) -> None:
            try:
                self._latest_depth = image_msg_to_depth_array(msg)
            except Exception as exc:  # noqa: BLE001 - keep the ROS node alive after bad image frames.
                self._latest_depth = None
                self.get_logger().warning(f'深度图转换失败: {exc}')
                return
            self._latest_depth_encoding = msg.encoding
            self._latest_depth_frame_id = msg.header.frame_id
            self._depth_history.append((
                stamp_to_nanoseconds(msg.header.stamp),
                self._latest_depth,
                self._latest_depth_encoding,
            ))

        def _on_camera_info(self, msg: CameraInfo) -> None:
            self._latest_camera_info = msg

        def _on_detections(self, msg: Detection2DArray) -> None:
            now = time.monotonic()
            if not self._projection_due(
                self._last_projection_time,
                now,
                self._projection_max_rate_hz,
            ):
                return
            self._last_projection_time = now

            projected = self._make_base_message(msg.header.stamp)

            if self._require_alignment and not self._alignment_valid:
                self._publish_invalid(projected, 'alignment_invalid')
                self._publish_known_multi_targets(msg.header.stamp, clear_if_not_holding=True)
                return
            if self._latest_depth is None:
                self._publish_invalid(projected, 'depth_missing')
                self._publish_known_multi_targets(msg.header.stamp, clear_if_not_holding=True)
                return
            if self._latest_camera_info is None:
                self._publish_invalid(projected, 'camera_info_missing')
                self._publish_known_multi_targets(msg.header.stamp, clear_if_not_holding=True)
                return

            candidate_detections = self._candidate_detections(msg.detections)
            if not candidate_detections:
                self._publish_invalid(projected, 'detection_missing')
                self._publish_known_multi_targets(msg.header.stamp, clear_if_not_holding=True)
                return

            projected_targets = []
            last_reason = 'projection_failed'
            for detection_index, detection in enumerate(candidate_detections[: self._multi_target_max_count]):
                pose, reason = self._project_detection(detection, msg.header.stamp)
                if pose is None:
                    last_reason = reason
                    continue
                projected_targets.append((detection_index, detection, pose))

            self._update_known_multi_targets(projected_targets)
            self._publish_known_multi_targets(msg.header.stamp)

            if not projected_targets:
                self._publish_invalid(projected, last_reason)
                return

            _best_index, best_target_detection, best_pose = max(
                projected_targets, key=lambda item: detection_score(item[1])
            )
            projected.valid = True
            projected.state = 'TARGET_VALID'
            projected.reason = f'rgbd_projection_ready:{detection_label(best_target_detection)}'
            projected.pose = best_pose
            self._last_valid_projected = projected
            self._projected_pub.publish(projected)

        @staticmethod
        def _projection_due(last_projection_time, now: float, max_rate_hz: float) -> bool:
            if last_projection_time is None or max_rate_hz <= 0.0:
                return True
            return now - last_projection_time >= (1.0 / max_rate_hz) - 1e-9

        def _candidate_detections(self, detections):
            if detections is None or len(detections) == 0:
                return []
            candidates = []
            for detection in detections:
                label = detection_label(detection)
                if self._allowed_classes and label not in self._allowed_classes:
                    continue
                if detection_score(detection) < self._min_score:
                    continue
                candidates.append(detection)
            candidates = sorted(candidates, key=detection_score, reverse=True)
            if not self._multi_target_one_per_class:
                return candidates
            best_by_label = {}
            for detection in candidates:
                label = detection_label(detection) or 'unknown'
                if label not in best_by_label:
                    best_by_label[label] = detection
            return list(best_by_label.values())

        def _project_detection(self, detection, stamp):
            u = float(detection.bbox.center.position.x)
            v = float(detection.bbox.center.position.y)
            depth_m = self._select_detection_depth(detection, stamp)
            if not math.isfinite(depth_m):
                return None, 'depth_invalid'

            camera_info = self._latest_camera_info
            fx = float(camera_info.k[0])
            fy = float(camera_info.k[4])
            cx = float(camera_info.k[2])
            cy = float(camera_info.k[5])
            try:
                x, y, z = pixel_to_camera_point(u, v, depth_m, fx, fy, cx, cy)
            except ValueError as exc:
                return None, str(exc)

            point = PointStamped()
            point.header.stamp = stamp
            point.header.frame_id = self._camera_frame_id
            point.point.x = x
            point.point.y = y
            point.point.z = z

            try:
                transform = self._tf_buffer.lookup_transform(
                    self._target_frame,
                    point.header.frame_id,
                    rclpy.time.Time(),
                    timeout=self._tf_timeout,
                )
                map_point = tf2_geometry_msgs.do_transform_point(point, transform)
            except Exception as exc:  # noqa: BLE001 - TF exceptions have several concrete types.
                return None, f'tf_unavailable:{exc}'

            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = self._target_frame
            pose.pose.position.x = map_point.point.x
            pose.pose.position.y = map_point.point.y
            pose.pose.position.z = map_point.point.z
            pose.pose.orientation.w = 1.0
            if not target_height_in_range(
                pose.pose.position.z, self._target_min_z_m, self._target_max_z_m
            ):
                return None, (
                    f'target_height_out_of_range:z={pose.pose.position.z:.3f},'
                    f'range=[{self._target_min_z_m:.3f},{self._target_max_z_m:.3f}]'
                )
            return pose, 'ok'

        def _select_detection_depth(self, detection, stamp) -> float:
            detection_stamp_ns = stamp_to_nanoseconds(stamp)
            samples = sorted(
                self._depth_history,
                key=lambda sample: abs(sample[0] - detection_stamp_ns),
            )
            u = float(detection.bbox.center.position.x)
            v = float(detection.bbox.center.position.y)
            for depth_stamp_ns, depth_image, encoding in samples:
                if (
                    detection_stamp_ns > 0
                    and abs(depth_stamp_ns - detection_stamp_ns) > self._depth_sync_tolerance_ns
                ):
                    continue
                depth_m = select_depth_for_detection(
                    depth_image,
                    u,
                    v,
                    float(detection.bbox.size_x),
                    float(detection.bbox.size_y),
                    self._depth_window_radius,
                    encoding,
                )
                if math.isfinite(depth_m):
                    return depth_m
            return math.nan

        def _make_base_message(self, stamp) -> ProjectedTarget:
            msg = ProjectedTarget()
            msg.header.stamp = stamp
            msg.header.frame_id = self._target_frame
            msg.pose = PoseStamped()
            msg.pose.header = msg.header
            msg.pose.pose.orientation.w = 1.0
            return msg

        def _publish_invalid(self, msg: ProjectedTarget, reason: str) -> None:
            msg.valid = False
            msg.state = 'TARGET_PENDING'
            msg.reason = reason
            if self._last_valid_projected is not None:
                msg.pose = self._last_valid_projected.pose
            self._projected_pub.publish(msg)

        def _target_key(self, target_index: int, detection) -> str:
            return f'{marker_namespace(detection_label(detection) or "unknown")}_{target_index}'

        def _update_known_multi_targets(self, projected_targets) -> None:
            if not self._multi_target_hold_last:
                self._known_multi_targets = {}
            assigned_keys = set()
            for _target_index, detection, pose in projected_targets:
                key = self._associate_multi_target(detection, pose, assigned_keys)
                if key is None:
                    key = self._update_candidate_multi_target(detection, pose, assigned_keys)
                if key is None:
                    continue
                assigned_keys.add(key)
                self._known_multi_targets[key] = (
                    self._target_index_from_key(key),
                    detection,
                    self._stabilize_multi_target_pose(key, pose),
                )
            self._merge_close_multi_targets()

        def _associate_multi_target(self, detection, pose, assigned_keys):
            label = detection_label(detection) or 'unknown'
            namespace = marker_namespace(label)

            if self._multi_target_one_per_class:
                key = f'{namespace}_0'
                if key in assigned_keys:
                    return None
                self._next_multi_target_index_by_namespace[namespace] = 1
                return key

            best_key = None
            best_distance = float('inf')

            for key, (_target_index, known_detection, known_pose) in self._known_multi_targets.items():
                if key in assigned_keys:
                    continue
                if marker_namespace(detection_label(known_detection) or 'unknown') != namespace:
                    continue
                distance = pose_distance_m(pose, known_pose)
                if distance < best_distance:
                    best_distance = distance
                    best_key = key

            if best_key is not None and best_distance <= self._multi_target_association_distance_m:
                return best_key

            for key, (_target_index, known_detection, known_pose) in self._known_multi_targets.items():
                if key not in assigned_keys:
                    continue
                if marker_namespace(detection_label(known_detection) or 'unknown') != namespace:
                    continue
                if pose_distance_m(pose, known_pose) <= self._multi_target_association_distance_m:
                    return None

            return None

        def _update_candidate_multi_target(self, detection, pose, assigned_keys):
            label = detection_label(detection) or 'unknown'
            namespace = marker_namespace(label)
            candidates = self._candidate_multi_targets.setdefault(namespace, [])
            best_index = None
            best_distance = float('inf')

            for index, (_count, _detection, candidate_pose) in enumerate(candidates):
                distance = pose_distance_m(pose, candidate_pose)
                if distance < best_distance:
                    best_distance = distance
                    best_index = index

            if best_index is None or best_distance > self._multi_target_candidate_distance_m:
                candidates.append([1, detection, pose])
                best_index = len(candidates) - 1
            else:
                count, candidate_detection, candidate_pose = candidates[best_index]
                alpha = self._multi_target_smoothing_alpha
                candidate_pose.pose.position.x = candidate_pose.pose.position.x + alpha * (
                    pose.pose.position.x - candidate_pose.pose.position.x
                )
                candidate_pose.pose.position.y = candidate_pose.pose.position.y + alpha * (
                    pose.pose.position.y - candidate_pose.pose.position.y
                )
                candidate_pose.pose.position.z = candidate_pose.pose.position.z + alpha * (
                    pose.pose.position.z - candidate_pose.pose.position.z
                )
                if detection_score(detection) >= detection_score(candidate_detection):
                    candidate_detection = detection
                count += 1
                candidates[best_index] = [count, candidate_detection, candidate_pose]

            count, _candidate_detection, candidate_pose = candidates[best_index]
            if not candidate_confirmation_reached(count, self._multi_target_new_target_confirm_count):
                return None

            if self._too_close_to_known_multi_target(namespace, candidate_pose, assigned_keys):
                del candidates[best_index]
                return None

            del candidates[best_index]
            return self._allocate_multi_target_key(namespace)

        def _too_close_to_known_multi_target(self, namespace: str, pose: PoseStamped, assigned_keys) -> bool:
            for key, (_target_index, known_detection, known_pose) in self._known_multi_targets.items():
                if marker_namespace(detection_label(known_detection) or 'unknown') != namespace:
                    continue
                if key in assigned_keys:
                    gate = self._multi_target_duplicate_same_frame_distance_m
                else:
                    gate = self._multi_target_new_target_min_separation_m
                if pose_distance_m(pose, known_pose) <= gate:
                    return True
            return False

        def _allocate_multi_target_key(self, namespace: str) -> str:
            target_index = self._next_multi_target_index_by_namespace.get(namespace, 0)
            while f'{namespace}_{target_index}' in self._known_multi_targets:
                target_index += 1
            self._next_multi_target_index_by_namespace[namespace] = target_index + 1
            return f'{namespace}_{target_index}'

        def _stabilize_multi_target_pose(self, key: str, incoming: PoseStamped) -> PoseStamped:
            known = self._known_multi_targets.get(key)
            if known is None:
                return incoming
            _target_index, _detection, previous = known
            alpha = self._multi_target_smoothing_alpha
            incoming.pose.position.x = previous.pose.position.x + alpha * (
                incoming.pose.position.x - previous.pose.position.x
            )
            incoming.pose.position.y = previous.pose.position.y + alpha * (
                incoming.pose.position.y - previous.pose.position.y
            )
            incoming.pose.position.z = previous.pose.position.z + alpha * (
                incoming.pose.position.z - previous.pose.position.z
            )
            return incoming

        def _merge_close_multi_targets(self) -> None:
            keys = list(self._known_multi_targets.keys())
            removed = set()
            for i, key_a in enumerate(keys):
                if key_a in removed or key_a not in self._known_multi_targets:
                    continue
                index_a, detection_a, pose_a = self._known_multi_targets[key_a]
                namespace_a = marker_namespace(detection_label(detection_a) or 'unknown')
                for key_b in keys[i + 1 :]:
                    if key_b in removed or key_b not in self._known_multi_targets:
                        continue
                    index_b, detection_b, pose_b = self._known_multi_targets[key_b]
                    if marker_namespace(detection_label(detection_b) or 'unknown') != namespace_a:
                        continue
                    if pose_distance_m(pose_a, pose_b) > self._multi_target_merge_distance_m:
                        continue
                    keep_key = key_a
                    drop_key = key_b
                    if detection_score(detection_b) > detection_score(detection_a):
                        keep_key = key_b
                        drop_key = key_a
                    removed.add(drop_key)
                    if keep_key == key_b:
                        index_a, detection_a, pose_a = index_b, detection_b, pose_b
            for key in removed:
                self._known_multi_targets.pop(key, None)

        @staticmethod
        def _target_index_from_key(key: str) -> int:
            try:
                return int(key.rsplit('_', 1)[1])
            except (IndexError, ValueError):
                return 0

        def _publish_known_multi_targets(self, stamp, clear_if_not_holding: bool = False) -> None:
            if clear_if_not_holding and not self._multi_target_hold_last:
                self._known_multi_targets = {}
            targets = list(self._known_multi_targets.values())
            self._publish_multi_target_markers(targets)
            self._publish_multi_target_detections(targets, stamp)

        def _publish_multi_target_markers(self, projected_targets) -> None:
            if self._multi_marker_pub is None:
                return

            marker_array = MarkerArray()
            current_keys = set()
            now = self.get_clock().now().to_msg()

            for target_index, detection, pose in projected_targets:
                label = detection_label(detection) or 'unknown'
                score = detection_score(detection)
                namespace = marker_namespace(label)
                marker_id = 1000 + target_index * 10
                marker_array.markers.append(
                    self._make_target_shape_marker(marker_id, namespace, label, target_index, score, pose)
                )
                marker_array.markers.append(
                    self._make_target_text_marker(marker_id + 1, namespace, label, target_index, score, pose)
                )
                current_keys.add((namespace, marker_id))
                current_keys.add((namespace, marker_id + 1))

            stale_keys = self._last_multi_marker_keys - current_keys
            for namespace, marker_id in stale_keys:
                marker_array.markers.append(self._delete_multi_marker(namespace, marker_id, now))

            cleanup_namespaces = (
                self._multi_target_cleanup_namespaces
                | {namespace for namespace, _marker_id in current_keys}
            ) - self._cleaned_multi_target_namespaces
            for namespace in cleanup_namespaces:
                for stale_index in range(self._multi_target_max_count):
                    stale_id = 1000 + stale_index * 10
                    if (namespace, stale_id) not in current_keys:
                        marker_array.markers.append(self._delete_multi_marker(namespace, stale_id, now))
                    if (namespace, stale_id + 1) not in current_keys:
                        marker_array.markers.append(self._delete_multi_marker(namespace, stale_id + 1, now))
            self._cleaned_multi_target_namespaces.update(cleanup_namespaces)

            self._last_multi_marker_keys = current_keys
            self._multi_marker_pub.publish(marker_array)

        def _delete_multi_marker(self, namespace: str, marker_id: int, stamp) -> Marker:
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self._target_frame
            marker.ns = namespace
            marker.id = marker_id
            marker.action = Marker.DELETE
            return marker

        def _apply_marker_lifetime(self, marker: Marker) -> None:
            seconds = int(self._multi_target_lifetime_sec)
            nanoseconds = int((self._multi_target_lifetime_sec - seconds) * 1e9)
            marker.lifetime.sec = seconds
            marker.lifetime.nanosec = nanoseconds

        def _make_target_shape_marker(
            self,
            marker_id: int,
            namespace: str,
            label: str,
            target_index: int,
            score: float,
            pose: PoseStamped,
        ) -> Marker:
            marker = Marker()
            marker.header.stamp = pose.header.stamp
            marker.header.frame_id = pose.header.frame_id
            marker.ns = namespace
            marker.id = marker_id
            marker.action = Marker.ADD
            marker.pose.position.x = pose.pose.position.x
            marker.pose.position.y = pose.pose.position.y
            marker.pose.position.z = pose.pose.position.z + 0.12
            marker.pose.orientation.w = 1.0
            shape = target_index % 4
            if shape == 0:
                marker.type = Marker.SPHERE
                marker.scale.x = 0.32
                marker.scale.y = 0.32
                marker.scale.z = 0.32
            elif shape == 1:
                marker.type = Marker.CUBE
                marker.scale.x = 0.34
                marker.scale.y = 0.34
                marker.scale.z = 0.22
            elif shape == 2:
                marker.type = Marker.CYLINDER
                marker.scale.x = 0.28
                marker.scale.y = 0.28
                marker.scale.z = 0.42
                marker.pose.position.z += 0.10
            else:
                marker.type = Marker.ARROW
                marker.scale.x = 0.42
                marker.scale.y = 0.12
                marker.scale.z = 0.12
            r, g, b = label_color(label)
            marker.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=max(0.45, min(1.0, 0.35 + score)))
            self._apply_marker_lifetime(marker)
            return marker

        def _publish_multi_target_detections(self, projected_targets, stamp) -> None:
            msg = Detection3DArray()
            msg.header.stamp = stamp
            msg.header.frame_id = self._target_frame

            for target_index, detection, pose in projected_targets:
                label = detection_label(detection) or 'unknown'
                score = detection_score(detection)

                result = ObjectHypothesisWithPose()
                result.hypothesis.class_id = label
                result.hypothesis.score = score
                result.pose.pose.position.x = pose.pose.position.x
                result.pose.pose.position.y = pose.pose.position.y
                result.pose.pose.position.z = pose.pose.position.z
                result.pose.pose.orientation.w = 1.0

                target = Detection3D()
                target.header.stamp = stamp
                target.header.frame_id = self._target_frame
                target.id = f'{marker_namespace(label)}_{target_index}'
                target.results.append(result)
                target.bbox.center.position.x = pose.pose.position.x
                target.bbox.center.position.y = pose.pose.position.y
                target.bbox.center.position.z = pose.pose.position.z
                target.bbox.center.orientation.w = 1.0
                target.bbox.size.x = 0.35
                target.bbox.size.y = 0.35
                target.bbox.size.z = 0.35
                msg.detections.append(target)

            self._multi_detections_pub.publish(msg)

        def _make_target_text_marker(
            self,
            marker_id: int,
            namespace: str,
            label: str,
            target_index: int,
            score: float,
            pose: PoseStamped,
        ) -> Marker:
            marker = Marker()
            marker.header.stamp = pose.header.stamp
            marker.header.frame_id = pose.header.frame_id
            marker.ns = namespace
            marker.id = marker_id
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.x = pose.pose.position.x
            marker.pose.position.y = pose.pose.position.y
            marker.pose.position.z = pose.pose.position.z + 0.56
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.18
            r, g, b = label_color(label)
            marker.color = ColorRGBA(r=float(r), g=float(g), b=float(b), a=1.0)
            marker.text = f'{label}_{target_index} {score:.2f}'
            self._apply_marker_lifetime(marker)
            return marker

    rclpy.init()
    node = RgbdTargetProjectionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
