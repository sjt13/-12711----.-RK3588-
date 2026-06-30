#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

FCU_URL="${FCU_URL:-serial:///dev/ttyS9:921600}"
FCU_PROTOCOL="${FCU_PROTOCOL:-v1.0}"
LOG_FILE="${UAV_FCU_LOG_FILE:-/tmp/uav_fcu_bringup.log}"
PID_FILE="${UAV_FCU_PID_FILE:-/tmp/uav_fcu_bringup.pid}"

if [ -f "$PID_FILE" ]; then
  old_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$old_pid" ] && kill -0 "$old_pid" 2>/dev/null; then
    echo "uav_fcu already running: pid=$old_pid log=$LOG_FILE"
    exit 0
  fi
fi

source /opt/ros/humble/setup.bash
source /home/elf/ros2_ws/install/setup.bash

/home/elf/ros2_ws/src/uav_bringup/scripts/uav_fcu_stop.sh >/tmp/uav_fcu_start_cleanup.log 2>&1 || true

nohup ros2 launch uav_bringup uav_fcu_bringup.launch.py \
  fcu_url:="$FCU_URL" \
  fcu_protocol:="$FCU_PROTOCOL" \
  start_mavros:=true \
  start_state:=true \
  start_action:=true \
  >"$LOG_FILE" 2>&1 &

pid="$!"
echo "$pid" > "$PID_FILE"
echo "uav_fcu started: pid=$pid log=$LOG_FILE fcu_url=$FCU_URL protocol=$FCU_PROTOCOL"
