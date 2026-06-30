#!/usr/bin/env bash
set -eo pipefail

WS="${UAV_RGB_RECORD_WS:-/home/elf/ros2_ws}"
TOPIC="${UAV_RGB_RECORD_TOPIC:-/uav/camera/color/image_raw}"
OUT_ROOT="${UAV_RGB_RECORD_OUT_ROOT:-/home/elf/dataset_bags/rgb}"
LOG_FILE="${UAV_RGB_RECORD_LOG_FILE:-/tmp/uav_rgb_record.log}"
PID_FILE="${UAV_RGB_RECORD_PID_FILE:-/tmp/uav_rgb_record.pid}"
BAG_FILE="${UAV_RGB_RECORD_BAG_FILE:-/tmp/uav_rgb_record_bag.txt}"

if [ -f "$PID_FILE" ]; then
  old_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$old_pid" ] && kill -0 "$old_pid" 2>/dev/null; then
    echo "uav_rgb_record already running: pid=$old_pid bag=$(cat "$BAG_FILE" 2>/dev/null || echo unknown) log=$LOG_FILE"
    exit 0
  fi
fi

mkdir -p "$OUT_ROOT"
stamp="$(date +%Y%m%d_%H%M%S)"
bag_dir="$OUT_ROOT/uav_rgb_$stamp"

set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

echo "checking topic: $TOPIC"
ros2 topic info --spin-time 2 "$TOPIC" >/tmp/uav_rgb_record_topic_check.log 2>&1 || {
  echo "warning: topic $TOPIC is not visible yet; recording will still start and wait for data"
}
cat /tmp/uav_rgb_record_topic_check.log || true

setsid bash -c '
  set -eo pipefail
  ws="$1"
  topic="$2"
  bag_dir="$3"
  set +u
  source /opt/ros/humble/setup.bash
  source "$ws/install/setup.bash"
  set -u
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
  exec ros2 bag record "$topic" -o "$bag_dir"
' bash "$WS" "$TOPIC" "$bag_dir" >"$LOG_FILE" 2>&1 &

pid="$!"
echo "$pid" > "$PID_FILE"
echo "$bag_dir" > "$BAG_FILE"

echo "uav_rgb_record started: pid=$pid topic=$TOPIC bag=$bag_dir log=$LOG_FILE"
echo "stop command: /home/elf/ros2_ws/src/uav_bringup/scripts/uav_rgb_record_stop.sh"
