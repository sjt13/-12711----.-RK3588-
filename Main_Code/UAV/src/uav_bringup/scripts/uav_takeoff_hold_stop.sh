#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_TAKEOFF_HOLD_PID_FILE:-/tmp/uav_takeoff_hold.pid}"

if [[ -f "$PID_FILE" ]]; then
  pid="$(cat "$PID_FILE")"
  if kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
    sleep 1
    kill -9 "$pid" 2>/dev/null || true
    echo "uav_takeoff_hold stopped: pid=$pid"
  fi
  rm -f "$PID_FILE"
else
  echo "uav_takeoff_hold pid file not found"
fi

pkill -f "ros2 launch uav_bringup uav_takeoff_hold.launch.py" 2>/dev/null || true
