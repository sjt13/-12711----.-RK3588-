#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_AUTONOMY_MAPPING_PID_FILE:-/tmp/uav_autonomy_mapping.pid}"

if [[ -f "$PID_FILE" ]]; then
  pid="$(cat "$PID_FILE")"
  if kill -0 "$pid" 2>/dev/null; then
    pkill -TERM -P "$pid" 2>/dev/null || true
    kill "$pid" 2>/dev/null || true
    sleep 1
    pkill -KILL -P "$pid" 2>/dev/null || true
    kill -9 "$pid" 2>/dev/null || true
    echo "uav_autonomy_mapping stopped: pid=$pid"
  fi
  rm -f "$PID_FILE"
else
  echo "uav_autonomy_mapping pid file not found"
fi

pkill -f "ros2 launch uav_bringup uav_autonomy_mapping.launch.py" 2>/dev/null || true
pkill -f "uav_slam_rgbd_relay_node|depthimage_to_laserscan_node|uav_lidar_safety_node|uav_bluesea_lidar|bluesea2_node|/uav_slam.*rtabmap|uav_rtabmap|uav_lidar_static_tf" 2>/dev/null || true
