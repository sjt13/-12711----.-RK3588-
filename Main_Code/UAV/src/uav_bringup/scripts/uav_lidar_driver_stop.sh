#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_LIDAR_DRIVER_PID_FILE:-/tmp/bluesea_uart.pid}"

if [ -f "$PID_FILE" ]; then
  pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$pid" ]; then
    kill "$pid" 2>/dev/null || true
  fi
  rm -f "$PID_FILE"
fi

pkill -f 'bluesea2_node|bluesea_node' 2>/dev/null || true
echo "uav_lidar_driver stopped"
