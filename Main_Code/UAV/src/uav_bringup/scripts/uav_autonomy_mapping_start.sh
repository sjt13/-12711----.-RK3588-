#!/usr/bin/env bash
set -eo pipefail

WS=/home/elf/ros2_ws
LOG_FILE="${UAV_AUTONOMY_MAPPING_LOG_FILE:-/tmp/uav_autonomy_mapping.log}"
PID_FILE="${UAV_AUTONOMY_MAPPING_PID_FILE:-/tmp/uav_autonomy_mapping.pid}"
EXTRA_ARGS=("$@")

has_launch_arg() {
  local key="$1"
  local arg
  for arg in "${EXTRA_ARGS[@]}"; do
    [[ "$arg" == "$key":=* ]] && return 0
  done
  return 1
}

if [[ -f "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
  echo "uav_autonomy_mapping is already running: pid=$(cat "$PID_FILE") log=$LOG_FILE"
  exit 0
fi

if [[ -f /tmp/uav_coop_bringup.pid ]] && kill -0 "$(cat /tmp/uav_coop_bringup.pid)" 2>/dev/null; then
  echo "uav_coop is running; starting autonomy mapping in shared-sensor mode."
  echo "Astra/T265 and camera TF will be reused from uav_coop to avoid hardware conflicts."
  has_launch_arg start_astra || EXTRA_ARGS+=(start_astra:=false)
  has_launch_arg start_t265 || EXTRA_ARGS+=(start_t265:=false)
  has_launch_arg publish_camera_static_tf || EXTRA_ARGS+=(publish_camera_static_tf:=false)
fi

if pgrep -f "bluesea2_node" >/dev/null 2>&1; then
  echo "An existing bluesea2_node is already running; not starting a second lidar driver."
  has_launch_arg start_lidar || EXTRA_ARGS+=(start_lidar:=false)
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

nohup ros2 launch uav_bringup uav_autonomy_mapping.launch.py "${EXTRA_ARGS[@]}" >"$LOG_FILE" 2>&1 &
pid="$!"
echo "$pid" > "$PID_FILE"
echo "uav_autonomy_mapping started: pid=$pid log=$LOG_FILE"
echo "This launch does not arm or take off. Use uav_takeoff_hold_start.sh --confirm-fly for flight."
