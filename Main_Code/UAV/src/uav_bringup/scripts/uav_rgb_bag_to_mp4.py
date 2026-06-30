#!/usr/bin/env python3
import argparse
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import Image


def image_to_bgr(msg: Image) -> np.ndarray:
    height = int(msg.height)
    width = int(msg.width)
    step = int(msg.step)
    encoding = (msg.encoding or "").lower()
    data = np.frombuffer(msg.data, dtype=np.uint8)

    if encoding in ("bgr8", "rgb8"):
        channels = 3
        row_width = width * channels
        image = data.reshape((height, step))[:, :row_width].reshape((height, width, channels))
        if encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return image

    if encoding in ("bgra8", "rgba8"):
        channels = 4
        row_width = width * channels
        image = data.reshape((height, step))[:, :row_width].reshape((height, width, channels))
        code = cv2.COLOR_BGRA2BGR if encoding == "bgra8" else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(image, code)

    if encoding in ("mono8", "8uc1"):
        image = data.reshape((height, step))[:, :width].reshape((height, width))
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

    if encoding in ("yuyv", "yuyv422", "yuv422_yuy2"):
        row_width = width * 2
        image = data.reshape((height, step))[:, :row_width].reshape((height, width, 2))
        return cv2.cvtColor(image, cv2.COLOR_YUV2BGR_YUY2)

    raise RuntimeError(f"unsupported image encoding: {msg.encoding}")


def convert_bag_to_mp4(bag_dir: Path, topic: str, output: Path, fps: float, max_frames: int) -> int:
    storage_options = StorageOptions(uri=str(bag_dir), storage_id="sqlite3")
    converter_options = ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    topics = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if topic not in topics:
        available = "\n".join(f"  {name}: {typ}" for name, typ in sorted(topics.items()))
        raise RuntimeError(f"topic {topic} not found in bag. Available topics:\n{available}")
    if topics[topic] != "sensor_msgs/msg/Image":
        raise RuntimeError(f"topic {topic} type is {topics[topic]}, expected sensor_msgs/msg/Image")

    output.parent.mkdir(parents=True, exist_ok=True)
    writer = None
    frame_count = 0

    while reader.has_next():
        name, data, _timestamp = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, Image)
        frame = image_to_bgr(msg)
        if writer is None:
            height, width = frame.shape[:2]
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(str(output), fourcc, fps, (width, height))
            if not writer.isOpened():
                raise RuntimeError(f"failed to open video writer: {output}")
            print(f"video writer opened: {output} {width}x{height} fps={fps}")
        writer.write(frame)
        frame_count += 1
        if frame_count % 100 == 0:
            print(f"converted frames: {frame_count}")
        if max_frames > 0 and frame_count >= max_frames:
            break

    if writer is not None:
        writer.release()
    return frame_count


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert UAV RGB rosbag2 Image topic to mp4.")
    parser.add_argument("bag_dir", help="rosbag2 directory, e.g. /home/elf/dataset_bags/rgb/uav_rgb_...")
    parser.add_argument("-t", "--topic", default="/uav/camera/color/image_raw")
    parser.add_argument("-o", "--output", default="", help="output mp4 path")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()

    bag_dir = Path(args.bag_dir).expanduser().resolve()
    if not bag_dir.exists():
        raise SystemExit(f"bag dir does not exist: {bag_dir}")
    output = Path(args.output).expanduser().resolve() if args.output else bag_dir.with_suffix(".mp4")

    rclpy.init(args=None)
    try:
        frames = convert_bag_to_mp4(bag_dir, args.topic, output, args.fps, args.max_frames)
    finally:
        rclpy.shutdown()

    print(f"done: frames={frames} output={output}")
    if frames == 0:
        raise SystemExit("no frames converted")


if __name__ == "__main__":
    main()
