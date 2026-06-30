import math
from typing import Optional


COCO_CLASS_ZH = {
    'person': '人',
    'bicycle': '自行车',
    'car': '汽车',
    'motorcycle': '摩托车',
    'airplane': '飞机',
    'bus': '公交车',
    'truck': '卡车',
    'traffic light': '交通灯',
    'cat': '猫',
    'dog': '狗',
    'backpack': '背包',
    'umbrella': '雨伞',
    'bottle': '瓶子',
    'cup': '杯子',
    'chair': '椅子',
    'couch': '沙发',
    'potted plant': '盆栽',
    'tv': '电视',
    'laptop': '笔记本电脑',
    'mouse': '鼠标',
    'keyboard': '键盘',
    'cell phone': '手机',
    'book': '书',
}


def format_xyz(pose_stamped: Optional[object]) -> str:
    if pose_stamped is None:
        return 'unavailable'
    position = pose_stamped.pose.position
    return f'x={position.x:.2f}, y={position.y:.2f}, z={position.z:.2f}'


def target_status(valid: bool, reason: str) -> str:
    state = 'valid' if valid else 'pending'
    return f'{state}: {reason or "no reason"}'


def format_meters(x: float, y: float, z: float, prefix: str = '') -> str:
    label = f'{prefix}: ' if prefix else ''
    return f'{label}x={x:.2f}m, y={y:.2f}m, z={z:.2f}m'


def detection_score(detection) -> float:
    if not getattr(detection, 'results', None):
        return 0.0
    return float(detection.results[0].hypothesis.score)


def detection_label(detection) -> str:
    if not getattr(detection, 'results', None):
        return '未知'
    class_id = str(detection.results[0].hypothesis.class_id or '未知')
    zh = COCO_CLASS_ZH.get(class_id)
    if zh:
        return f'{zh}({class_id})'
    return class_id


def main() -> None:
    import rclpy
    import tf2_geometry_msgs
    import tf2_ros
    from geometry_msgs.msg import Point, PointStamped, PoseStamped
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import ColorRGBA
    from uav_interfaces.msg import AlignmentStatus, ProjectedTarget
    from visualization_msgs.msg import Marker, MarkerArray
    from vision_msgs.msg import Detection2DArray

    class RvizStatusMarkerNode(Node):
        def __init__(self) -> None:
            super().__init__('rviz_status_marker_node')
            self.declare_parameter('marker_topic', '/uav/shared/rviz_markers')
            self.declare_parameter('compat_marker_topic', '/uav/visualization_marker_array')
            self.declare_parameter('map_frame', 'uav_map')
            self.declare_parameter('publish_rate_hz', 20.0)
            self.declare_parameter('include_pose_markers', True)
            self.declare_parameter('publish_status_text', False)
            self.declare_parameter('publish_target_info_text', True)
            self.declare_parameter('cleanup_legacy_markers', True)
            self.declare_parameter('detections_topic', '/uav/yolo/detections')
            self.declare_parameter('alignment_topic', '/uav/shared/alignment_status')
            self.declare_parameter('uav_pose_topic', '/uav/shared/uav_pose')
            self.declare_parameter('target_pose_topic', '/uav/shared/target_pose')
            self.declare_parameter('projected_target_topic', '/uav/shared/projected_target')
            self.declare_parameter('uav_frame', 'uav/base_link')
            self.declare_parameter('car_frame', 'car/base_link')
            self.declare_parameter('info_text_frame', 'uav_map')
            self.declare_parameter('info_text_x', -2.6)
            self.declare_parameter('info_text_y', 1.6)
            self.declare_parameter('info_text_z', 1.7)
            self.declare_parameter('info_text_scale', 0.16)

            self._map_frame = self.get_parameter('map_frame').value
            marker_topic = self.get_parameter('marker_topic').value
            compat_marker_topic = self.get_parameter('compat_marker_topic').value
            self._include_pose_markers = bool(self.get_parameter('include_pose_markers').value)
            self._publish_status_text = bool(self.get_parameter('publish_status_text').value)
            self._publish_target_info_text = bool(self.get_parameter('publish_target_info_text').value)
            self._cleanup_legacy_markers = bool(self.get_parameter('cleanup_legacy_markers').value)
            self._uav_frame = str(self.get_parameter('uav_frame').value)
            self._car_frame = str(self.get_parameter('car_frame').value)
            self._info_text_frame = str(self.get_parameter('info_text_frame').value)
            self._info_text_x = float(self.get_parameter('info_text_x').value)
            self._info_text_y = float(self.get_parameter('info_text_y').value)
            self._info_text_z = float(self.get_parameter('info_text_z').value)
            self._info_text_scale = float(self.get_parameter('info_text_scale').value)
            self._cleanup_published = False
            self._target_star_delete_published = False
            self._alignment: Optional[AlignmentStatus] = None
            self._uav_pose: Optional[PoseStamped] = None
            self._target_pose: Optional[PoseStamped] = None
            self._projected_target: Optional[ProjectedTarget] = None
            self._latest_detection = None
            self._zero_duration = Duration(nanoseconds=0)
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

            self._marker_pub = self.create_publisher(MarkerArray, marker_topic, 10)
            self._compat_marker_pub = None
            if compat_marker_topic and compat_marker_topic != marker_topic:
                self._compat_marker_pub = self.create_publisher(MarkerArray, compat_marker_topic, 10)

            self.create_subscription(
                AlignmentStatus, self.get_parameter('alignment_topic').value, self._on_alignment, 10
            )
            self.create_subscription(
                PoseStamped, self.get_parameter('uav_pose_topic').value, self._on_uav_pose, 10
            )
            self.create_subscription(
                PoseStamped, self.get_parameter('target_pose_topic').value, self._on_target_pose, 10
            )
            self.create_subscription(
                ProjectedTarget,
                self.get_parameter('projected_target_topic').value,
                self._on_projected_target,
                10,
            )
            self.create_subscription(
                Detection2DArray,
                self.get_parameter('detections_topic').value,
                self._on_detections,
                10,
            )
            publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
            self.create_timer(1.0 / max(publish_rate_hz, 0.1), self._publish_markers)
            self.get_logger().info(
                f'rviz_status_marker_node started: marker_topic={marker_topic}, '
                f'compat_marker_topic={compat_marker_topic}'
            )

        def _on_alignment(self, msg: AlignmentStatus) -> None:
            self._alignment = msg

        def _on_uav_pose(self, msg: PoseStamped) -> None:
            self._uav_pose = msg

        def _on_target_pose(self, msg: PoseStamped) -> None:
            self._target_pose = msg

        def _on_projected_target(self, msg: ProjectedTarget) -> None:
            self._projected_target = msg

        def _on_detections(self, msg: Detection2DArray) -> None:
            if not msg.detections:
                self._latest_detection = None
                return
            self._latest_detection = max(msg.detections, key=detection_score)

        def _publish_markers(self) -> None:
            markers = MarkerArray()
            if self._cleanup_legacy_markers and not self._cleanup_published:
                markers.markers.extend(self._delete_legacy_pose_markers())
                self._cleanup_published = True
            if self._publish_status_text:
                markers.markers.append(self._make_text_marker(0, self._status_text(), 0.0, 0.0, 1.5))
            if self._publish_target_info_text:
                markers.markers.append(self._make_target_info_text_marker())
            if self._include_pose_markers and self._target_pose is not None:
                self._target_star_delete_published = False
                markers.markers.extend(self._make_target_star_markers(30, self._target_pose))
            elif not self._target_star_delete_published:
                markers.markers.extend(self._delete_target_star_markers())
                self._target_star_delete_published = True
            self._marker_pub.publish(markers)
            if self._compat_marker_pub is not None:
                self._compat_marker_pub.publish(markers)

        def _status_text(self) -> str:
            if self._alignment is None:
                alignment_text = 'alignment: unavailable'
            else:
                alignment_state = 'valid' if self._alignment.valid else 'pending'
                alignment_text = f'alignment: {alignment_state} ({self._alignment.reason})'

            if self._projected_target is None:
                target_text = 'target: unavailable'
            else:
                target_text = f'target: {target_status(self._projected_target.valid, self._projected_target.reason)}'

            return '\n'.join([
                alignment_text,
                f'uav: {format_xyz(self._uav_pose)}',
                f'target pose: {format_xyz(self._target_pose)}',
                target_text,
            ])

        def _target_info_text(self) -> str:
            target_pose = self._target_pose or (
                self._projected_target.pose if self._projected_target is not None else None
            )
            if self._latest_detection is None:
                object_text = '目标物: 未识别'
            else:
                object_text = (
                    f'目标物: {detection_label(self._latest_detection)} '
                    f'置信度={detection_score(self._latest_detection):.2f}'
                )

            if target_pose is None:
                map_text = '目标点(map): 暂无'
                uav_text = '相对飞机: 暂无'
                car_text = '相对小车: --'
            else:
                pos = target_pose.pose.position
                map_text = format_meters(pos.x, pos.y, pos.z, '目标点(map)')
                uav_text = self._relative_text(target_pose, self._uav_frame, '相对飞机')
                car_text = self._relative_text(target_pose, self._car_frame, '相对小车', blank_when_missing=True)

            if self._projected_target is None:
                state_text = '状态: 暂无深度投影'
            elif self._projected_target.valid:
                state_text = '状态: 有效'
            else:
                state_text = f'状态: 待定({self._projected_target.reason})'

            return '\n'.join([
                '目标信息',
                object_text,
                map_text,
                uav_text,
                car_text,
                state_text,
            ])

        def _relative_text(
            self,
            target_pose: PoseStamped,
            frame_id: str,
            label: str,
            blank_when_missing: bool = False,
        ) -> str:
            if not frame_id:
                return f'{label}: --' if blank_when_missing else f'{label}: 暂无'
            source_frame = target_pose.header.frame_id or self._map_frame
            try:
                if self._tf_buffer.can_transform(
                    frame_id,
                    source_frame,
                    rclpy.time.Time(),
                    timeout=self._zero_duration,
                ):
                    point = PointStamped()
                    point.header = target_pose.header
                    point.header.frame_id = source_frame
                    point.point = target_pose.pose.position
                    transform = self._tf_buffer.lookup_transform(
                        frame_id,
                        source_frame,
                        rclpy.time.Time(),
                    )
                    relative = tf2_geometry_msgs.do_transform_point(point, transform).point
                    return format_meters(relative.x, relative.y, relative.z, label)
            except Exception:  # noqa: BLE001 - best-effort display text should never stop markers.
                pass

            if blank_when_missing:
                return f'{label}: --'
            if self._uav_pose is not None and source_frame == (self._uav_pose.header.frame_id or self._map_frame):
                target = target_pose.pose.position
                uav = self._uav_pose.pose.position
                return format_meters(target.x - uav.x, target.y - uav.y, target.z - uav.z, f'{label}(map差)')
            return f'{label}: 暂无TF'

        def _make_target_info_text_marker(self) -> Marker:
            return self._make_text_marker(
                3,
                self._target_info_text(),
                self._info_text_x,
                self._info_text_y,
                self._info_text_z,
                namespace='target_info_text',
                frame_id=self._info_text_frame,
                scale=self._info_text_scale,
                color=ColorRGBA(r=0.88, g=1.0, b=0.82, a=1.0),
            )

        def _make_text_marker(
            self,
            marker_id: int,
            text: str,
            x: float,
            y: float,
            z: float,
            namespace: str = 'shared_status',
            frame_id: Optional[str] = None,
            scale: Optional[float] = None,
            color: Optional[ColorRGBA] = None,
        ) -> Marker:
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = frame_id or self._map_frame
            marker.ns = namespace
            marker.id = marker_id
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = z
            marker.pose.orientation.w = 1.0
            marker.scale.z = scale if scale is not None else 0.28
            marker.color = color if color is not None else ColorRGBA(r=0.95, g=0.95, b=0.95, a=1.0)
            marker.text = text
            return marker

        def _make_target_star_markers(self, base_id: int, pose: PoseStamped):
            halo = self._base_marker(base_id, 'target_star_halo', pose)
            halo.type = Marker.SPHERE
            halo.pose.position.z += 0.04
            halo.scale.x = 0.42
            halo.scale.y = 0.42
            halo.scale.z = 0.06
            halo.color = ColorRGBA(r=1.0, g=0.25, b=0.1, a=0.28)

            star = self._base_marker(base_id + 1, 'target_star', pose)
            star.type = Marker.TRIANGLE_LIST
            star.pose.position.z += 0.08
            star.scale.x = 1.0
            star.scale.y = 1.0
            star.scale.z = 1.0
            star.color = ColorRGBA(r=1.0, g=0.78, b=0.08, a=1.0)
            outer = 0.28
            inner = 0.115
            vertices = []
            for index in range(10):
                radius = outer if index % 2 == 0 else inner
                angle = math.pi / 2.0 + index * math.pi / 5.0
                vertices.append(self._point(radius * math.cos(angle), radius * math.sin(angle), 0.0))
            center = self._point(0.0, 0.0, 0.0)
            for index in range(10):
                star.points.append(center)
                star.points.append(vertices[index])
                star.points.append(vertices[(index + 1) % 10])
            return [halo, star]

        def _delete_legacy_pose_markers(self):
            deletes = []
            for namespace, marker_id in (
                ('uav_pose', 1),
                ('target_pose', 2),
                ('uav_model_body', 10),
                ('uav_model_arms', 11),
                ('uav_model_nose', 12),
                ('uav_model_rotors', 13),
            ):
                deletes.append(self._delete_marker(namespace, marker_id))
            return deletes

        def _delete_target_star_markers(self):
            return [
                self._delete_marker('target_star_halo', 30),
                self._delete_marker('target_star', 31),
            ]

        def _delete_marker(self, namespace: str, marker_id: int) -> Marker:
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = self._map_frame
            marker.ns = namespace
            marker.id = marker_id
            marker.action = Marker.DELETE
            return marker

        @staticmethod
        def _base_marker(marker_id: int, namespace: str, pose: PoseStamped) -> Marker:
            marker = Marker()
            marker.header.stamp = pose.header.stamp
            marker.header.frame_id = pose.header.frame_id
            marker.ns = namespace
            marker.id = marker_id
            marker.action = Marker.ADD
            marker.pose.position.x = pose.pose.position.x
            marker.pose.position.y = pose.pose.position.y
            marker.pose.position.z = pose.pose.position.z
            marker.pose.orientation.x = pose.pose.orientation.x
            marker.pose.orientation.y = pose.pose.orientation.y
            marker.pose.orientation.z = pose.pose.orientation.z
            marker.pose.orientation.w = pose.pose.orientation.w
            return marker

        @staticmethod
        def _point(x: float, y: float, z: float) -> Point:
            point = Point()
            point.x = float(x)
            point.y = float(y)
            point.z = float(z)
            return point

    rclpy.init()
    node = RvizStatusMarkerNode()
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
