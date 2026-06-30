#!/usr/bin/env bash
set -euo pipefail
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ROS_WS="${ROS_WS:-$HOME/ros2_ws}"
LOG_FILE="${UAV_COOP_LOG:-/tmp/uav_coop_bringup.log}"
PID_FILE="${UAV_COOP_PID:-/tmp/uav_coop_bringup.pid}"
CONFIG_FILE="${UAV_COOP_TF_CONFIG:-$ROS_WS/src/uav_bringup/config/uav_coop_tf.env}"
MJPEG_LOG_FILE="${UAV_COOP_MJPEG_LOG:-/tmp/yolo_mjpeg_server.log}"
MJPEG_PID_FILE="${UAV_COOP_MJPEG_PID:-/tmp/yolo_mjpeg_server.pid}"
MJPEG_STREAM=false
MJPEG_PORT="${UAV_COOP_MJPEG_PORT:-8080}"
RVIZ=false
RVIZ_MODE=detailed
REMOTE_RVIZ=false
EXTRA_ARGS=()
CONFIG_ARGS=()
DEFAULT_ARGS=()

append_launch_arg() {
  local launch_name="$1"
  local env_name="$2"
  local value="${!env_name-}"
  if [ -n "$value" ]; then
    CONFIG_ARGS+=("${launch_name}:=${value}")
  fi
}

has_launch_arg() {
  local launch_name="$1"
  local arg
  for arg in "${CONFIG_ARGS[@]}" "${EXTRA_ARGS[@]}"; do
    if [[ "$arg" == "${launch_name}:="* ]]; then
      return 0
    fi
  done
  return 1
}

append_default_launch_arg() {
  local launch_name="$1"
  local value="$2"
  if ! has_launch_arg "$launch_name"; then
    DEFAULT_ARGS+=("${launch_name}:=${value}")
  fi
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --rviz)
      RVIZ=true
      RVIZ_MODE=detailed
      shift
      ;;
    --rviz-light)
      RVIZ=true
      RVIZ_MODE=light
      shift
      ;;
    --rviz-detailed)
      RVIZ=true
      RVIZ_MODE=detailed
      shift
      ;;
    --remote-rviz|--rviz-remote)
      RVIZ=false
      REMOTE_RVIZ=true
      RVIZ_MODE=remote
      shift
      ;;
    --mjpeg-stream)
      MJPEG_STREAM=true
      shift
      ;;
    --mjpeg-port)
      if [ "$#" -lt 2 ]; then
        echo "--mjpeg-port requires a port value" >&2
        exit 2
      fi
      MJPEG_PORT="$2"
      shift 2
      ;;
    --mjpeg-port=*)
      MJPEG_PORT="${1#*=}"
      shift
      ;;
    --no-rviz)
      RVIZ=false
      shift
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

if [ -s "$PID_FILE" ]; then
  OLD_PID="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$OLD_PID" ] && kill -0 "$OLD_PID" 2>/dev/null; then
    echo "uav_coop already running: pid=$OLD_PID log=$LOG_FILE"
    exit 0
  fi
fi

mkdir -p "$(dirname "$LOG_FILE")"
rm -f "$LOG_FILE"

if [ "$RVIZ" = true ]; then
  RVIZ_ARG="start_rviz:=true"
  RVIZ_MARKERS_ARG="publish_rviz_status_markers:=true"
elif [ "$REMOTE_RVIZ" = true ]; then
  RVIZ_ARG="start_rviz:=false"
  RVIZ_MARKERS_ARG="publish_rviz_status_markers:=true"
else
  RVIZ_ARG="start_rviz:=false"
  RVIZ_MARKERS_ARG="publish_rviz_status_markers:=false"
fi

if [ -f "$CONFIG_FILE" ]; then
  set -a
  . "$CONFIG_FILE"
  set +a

  append_launch_arg "preflight" "UAV_COOP_PREFLIGHT"
  append_launch_arg "manual_alignment_valid" "UAV_COOP_MANUAL_ALIGNMENT_VALID"
  append_launch_arg "require_map" "UAV_COOP_REQUIRE_MAP"
  append_launch_arg "map_to_uav_odom_x" "UAV_COOP_MAP_TO_UAV_ODOM_X"
  append_launch_arg "map_to_uav_odom_y" "UAV_COOP_MAP_TO_UAV_ODOM_Y"
  append_launch_arg "map_to_uav_odom_z" "UAV_COOP_MAP_TO_UAV_ODOM_Z"
  append_launch_arg "map_to_uav_odom_yaw" "UAV_COOP_MAP_TO_UAV_ODOM_YAW"
  append_launch_arg "camera_parent_frame" "UAV_COOP_CAMERA_PARENT_FRAME"
  append_launch_arg "camera_frame_id" "UAV_COOP_CAMERA_FRAME_ID"
  append_launch_arg "camera_tf_x" "UAV_COOP_CAMERA_TF_X"
  append_launch_arg "camera_tf_y" "UAV_COOP_CAMERA_TF_Y"
  append_launch_arg "camera_tf_z" "UAV_COOP_CAMERA_TF_Z"
  append_launch_arg "camera_tf_roll" "UAV_COOP_CAMERA_TF_ROLL"
  append_launch_arg "camera_tf_pitch" "UAV_COOP_CAMERA_TF_PITCH"
  append_launch_arg "camera_tf_yaw" "UAV_COOP_CAMERA_TF_YAW"
  append_launch_arg "astra_link_parent_frame" "UAV_COOP_ASTRA_LINK_PARENT_FRAME"
  append_launch_arg "astra_link_frame" "UAV_COOP_ASTRA_LINK_FRAME"
  append_launch_arg "astra_link_tf_x" "UAV_COOP_ASTRA_LINK_TF_X"
  append_launch_arg "astra_link_tf_y" "UAV_COOP_ASTRA_LINK_TF_Y"
  append_launch_arg "astra_link_tf_z" "UAV_COOP_ASTRA_LINK_TF_Z"
  append_launch_arg "astra_link_tf_roll" "UAV_COOP_ASTRA_LINK_TF_ROLL"
  append_launch_arg "astra_link_tf_pitch" "UAV_COOP_ASTRA_LINK_TF_PITCH"
  append_launch_arg "astra_link_tf_yaw" "UAV_COOP_ASTRA_LINK_TF_YAW"
fi

if [ "$RVIZ" = true ]; then
  if [ "$RVIZ_MODE" = detailed ]; then
    append_default_launch_arg "rviz_config" "$ROS_WS/src/coordination_manager/rviz/uav_shared_map_detailed.rviz"
    append_default_launch_arg "yolo_publish_annotated_image" "true"
    append_default_launch_arg "rviz_marker_publish_rate_hz" "20.0"
    append_default_launch_arg "rviz_marker_include_pose_markers" "true"
  else
    append_default_launch_arg "rviz_config" "$ROS_WS/src/coordination_manager/rviz/uav_shared_map_light.rviz"
    append_default_launch_arg "yolo_publish_annotated_image" "false"
    append_default_launch_arg "rviz_marker_publish_rate_hz" "5.0"
    append_default_launch_arg "rviz_marker_include_pose_markers" "false"
  fi
elif [ "$REMOTE_RVIZ" = true ]; then
  if [ "$MJPEG_STREAM" = true ]; then
    append_default_launch_arg "yolo_publish_annotated_image" "true"
  else
    append_default_launch_arg "yolo_publish_annotated_image" "false"
  fi
  append_default_launch_arg "rviz_marker_publish_rate_hz" "20.0"
  append_default_launch_arg "rviz_marker_include_pose_markers" "false"
  append_default_launch_arg "rviz_marker_publish_target_info_text" "true"
  append_default_launch_arg "target_allowed_classes" "all"
else
  append_default_launch_arg "yolo_publish_annotated_image" "false"
fi

setsid bash -c '
  set -euo pipefail
  ROS_WS="$1"
  shift
  export DISPLAY="${DISPLAY:-:0}"
  export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
  cd "$ROS_WS"
  set +u
  . /opt/ros/humble/setup.bash
  . install/setup.bash
  set -u
  exec ros2 launch uav_bringup uav_coop_bringup.launch.py "$@"
' bash "$ROS_WS" "$RVIZ_ARG" "$RVIZ_MARKERS_ARG" "${CONFIG_ARGS[@]}" "${DEFAULT_ARGS[@]}" "${EXTRA_ARGS[@]}" >>"$LOG_FILE" 2>&1 < /dev/null &

PID="$!"
echo "$PID" > "$PID_FILE"

if [ "$MJPEG_STREAM" = true ]; then
  rm -f "$MJPEG_LOG_FILE"
  setsid bash -c '
    set -euo pipefail
    ROS_WS="$1"
    MJPEG_PORT="$2"
    shift 2
    cd "$ROS_WS"
    set +u
    . /opt/ros/humble/setup.bash
    . install/setup.bash
    set -u
    exec python3 "$ROS_WS/src/uav_bringup/scripts/yolo_mjpeg_server.py" --host 0.0.0.0 --port "$MJPEG_PORT" --topic /uav/yolo/image_annotated/compressed --reliability reliable
  ' bash "$ROS_WS" "$MJPEG_PORT" >>"$MJPEG_LOG_FILE" 2>&1 < /dev/null &
  MJPEG_PID="$!"
  echo "$MJPEG_PID" > "$MJPEG_PID_FILE"
  echo "yolo_mjpeg started: pid=$MJPEG_PID log=$MJPEG_LOG_FILE url=http://$(hostname -I | awk '{print $1}'):${MJPEG_PORT}/yolo.mjpg"
fi

echo "uav_coop started: pid=$PID log=$LOG_FILE rviz=$RVIZ rviz_mode=$RVIZ_MODE remote_rviz=$REMOTE_RVIZ mjpeg_stream=$MJPEG_STREAM"
