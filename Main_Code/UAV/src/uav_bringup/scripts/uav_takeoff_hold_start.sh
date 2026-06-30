#!/usr/bin/env bash
set -eo pipefail

WS=/home/elf/ros2_ws
LOG_FILE="${UAV_TAKEOFF_HOLD_LOG_FILE:-/tmp/uav_takeoff_hold.log}"
PID_FILE="${UAV_TAKEOFF_HOLD_PID_FILE:-/tmp/uav_takeoff_hold.pid}"
CONFIRM=false
HEIGHT=1.0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --confirm-fly)
      CONFIRM=true
      shift
      ;;
    --height)
      HEIGHT="${2:?missing height value}"
      shift 2
      ;;
    *)
      echo "Unknown argument: $1"
      echo "Usage: uav_takeoff_hold_start.sh --confirm-fly [--height 1.0]"
      exit 2
      ;;
  esac
done

if [[ "$CONFIRM" != "true" ]]; then
  echo "Refusing to arm/take off without --confirm-fly."
  echo "Usage: uav_takeoff_hold_start.sh --confirm-fly [--height 1.0]"
  exit 2
fi

if [[ -f "$PID_FILE" ]] && kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
  echo "uav_takeoff_hold is already running: pid=$(cat "$PID_FILE") log=$LOG_FILE"
  exit 0
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

"$WS/src/uav_bringup/scripts/uav_fcu_start.sh" >/tmp/uav_takeoff_fcu_start.log 2>&1 || true

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

nohup ros2 launch uav_bringup uav_takeoff_hold.launch.py \
  confirm_fly:=true target_altitude_m:="$HEIGHT" >"$LOG_FILE" 2>&1 &
pid="$!"
echo "$pid" > "$PID_FILE"
echo "uav_takeoff_hold started: pid=$pid log=$LOG_FILE target_altitude_m=$HEIGHT"
