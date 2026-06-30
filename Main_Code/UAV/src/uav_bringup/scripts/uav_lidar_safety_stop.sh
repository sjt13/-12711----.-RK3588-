#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_LIDAR_SAFETY_PID_FILE:-/tmp/uav_lidar_safety.pid}"

if [ -f "$PID_FILE" ]; then
  pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
    sleep 1
    kill -9 "$pid" 2>/dev/null || true
  fi
  rm -f "$PID_FILE"
fi

pkill -f 'ros2 launch uav_bringup uav_lidar_safety.launch.py' 2>/dev/null || true
pkill -f 'uav_autonomy_core.*lidar_safety_node' 2>/dev/null || true

echo "uav_lidar_safety stopped"
