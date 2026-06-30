#!/usr/bin/env python3
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage


latest_lock = threading.Lock()
latest_frame = None
latest_stamp = None
latest_count = 0


class CompressedImageCache(Node):
    def __init__(self, topic, reliability):
        super().__init__("yolo_mjpeg_server")
        reliability_policy = (
            ReliabilityPolicy.RELIABLE
            if reliability.lower() == "reliable"
            else ReliabilityPolicy.BEST_EFFORT
        )
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=3,
            reliability=reliability_policy,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(CompressedImage, topic, self._on_image, qos)
        self.get_logger().info(
            f"serving ROS2 compressed topic {topic} as MJPEG, reliability={reliability}"
        )

    def _on_image(self, msg):
        global latest_frame, latest_stamp, latest_count
        if msg.format and "jpeg" not in msg.format.lower() and "jpg" not in msg.format.lower():
            self.get_logger().warn(f"unsupported compressed format: {msg.format}")
            return
        with latest_lock:
            latest_frame = bytes(msg.data)
            latest_stamp = time.time()
            latest_count += 1


class Handler(BaseHTTPRequestHandler):
    server_version = "YoloMjpegServer/1.0"

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = (
                "<html><head><title>YOLO MJPEG</title></head>"
                "<body><h3>YOLO annotated stream</h3>"
                "<img src='/yolo.mjpg' style='max-width:100%;height:auto'/>"
                "<p><a href='/snapshot.jpg'>snapshot</a> | "
                "<a href='/status'>status</a></p></body></html>"
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/status":
            with latest_lock:
                age = -1.0 if latest_stamp is None else time.time() - latest_stamp
                count = latest_count
                size = 0 if latest_frame is None else len(latest_frame)
            body = f"frames={count}\nage_sec={age:.3f}\nlast_jpeg_bytes={size}\n".encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/snapshot.jpg":
            with latest_lock:
                frame = latest_frame
            if frame is None:
                self.send_error(503, "no frame yet")
                return
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()
            self.wfile.write(frame)
            return
        if self.path != "/yolo.mjpg":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Age", "0")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()

        last_sent = None
        while True:
            with latest_lock:
                frame = latest_frame
                stamp = latest_stamp
            if frame is None or stamp == last_sent:
                time.sleep(0.01)
                continue
            last_sent = stamp
            try:
                self.wfile.write(b"--frame\r\n")
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                break

    def log_message(self, fmt, *args):
        return


def spin_ros(node):
    rclpy.spin(node)


def main():
    import argparse

    parser = argparse.ArgumentParser(description="Expose a ROS2 CompressedImage topic as HTTP MJPEG.")
    parser.add_argument("--topic", default="/yolo/image_annotated/compressed")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--reliability", choices=("best_effort", "reliable"), default="reliable")
    args = parser.parse_args()

    rclpy.init()
    node = CompressedImageCache(args.topic, args.reliability)
    ros_thread = threading.Thread(target=spin_ros, args=(node,), daemon=True)
    ros_thread.start()

    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    node.get_logger().info(f"MJPEG stream listening on http://{args.host}:{args.port}/yolo.mjpg")
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
