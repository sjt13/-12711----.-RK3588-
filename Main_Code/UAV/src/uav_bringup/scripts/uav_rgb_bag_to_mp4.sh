#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "usage: $0 BAG_DIR [OUTPUT_MP4]"
  echo "example: $0 /home/elf/dataset_bags/rgb/uav_rgb_20260601_083322"
  exit 2
fi

BAG_DIR="$1"
OUTPUT="${2:-}"
FPS="${UAV_RGB_VIDEO_FPS:-30.0}"
TOPIC="${UAV_RGB_RECORD_TOPIC:-/uav/camera/color/image_raw}"
SCRIPT="/home/elf/ros2_ws/src/uav_bringup/scripts/uav_rgb_bag_to_mp4.py"

set +u
source /opt/ros/humble/setup.bash
source /home/elf/ros2_ws/install/setup.bash 2>/dev/null || true
set -u

if [ -n "$OUTPUT" ]; then
  python3 "$SCRIPT" "$BAG_DIR" --topic "$TOPIC" --fps "$FPS" --output "$OUTPUT"
else
  python3 "$SCRIPT" "$BAG_DIR" --topic "$TOPIC" --fps "$FPS"
fi
