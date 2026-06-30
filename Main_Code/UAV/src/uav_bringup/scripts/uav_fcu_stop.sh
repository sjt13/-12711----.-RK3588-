#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_FCU_PID_FILE:-/tmp/uav_fcu_bringup.pid}"

if [ -f "$PID_FILE" ]; then
  pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill "$pid" 2>/dev/null || true
    sleep 2
    kill -9 "$pid" 2>/dev/null || true
  fi
  rm -f "$PID_FILE"
fi

pkill -f 'ros2 launch uav_bringup uav_fcu_bringup.launch.py' 2>/dev/null || true
pkill -f 'mavros_node' 2>/dev/null || true
pkill -f 'uav_state_node.state_node' 2>/dev/null || true
pkill -f 'uav_action_node.action_node' 2>/dev/null || true
pkill -f '/home/elf/ros2_ws/install/uav_state_node' 2>/dev/null || true
pkill -f '/home/elf/ros2_ws/install/uav_action_node' 2>/dev/null || true
sleep 1

echo "uav_fcu stopped"
