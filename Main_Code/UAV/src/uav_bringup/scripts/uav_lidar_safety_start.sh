#!/usr/bin/env bash
set -eo pipefail

LOG_FILE="${UAV_LIDAR_SAFETY_LOG_FILE:-/tmp/uav_lidar_safety.log}"
PID_FILE="${UAV_LIDAR_SAFETY_PID_FILE:-/tmp/uav_lidar_safety.pid}"
SCAN_TOPIC="${SCAN_TOPIC:-/uav/lidar/scan}"

/home/elf/ros2_ws/src/uav_bringup/scripts/uav_lidar_safety_stop.sh >/tmp/uav_lidar_safety_start_cleanup.log 2>&1 || true

source /opt/ros/humble/setup.bash
source /home/elf/ros2_ws/install/setup.bash

nohup ros2 launch uav_bringup uav_lidar_safety.launch.py \
  scan_topic:="$SCAN_TOPIC" \
  >"$LOG_FILE" 2>&1 &

pid="$!"
echo "$pid" > "$PID_FILE"
echo "uav_lidar_safety started: pid=$pid log=$LOG_FILE scan_topic=$SCAN_TOPIC"
