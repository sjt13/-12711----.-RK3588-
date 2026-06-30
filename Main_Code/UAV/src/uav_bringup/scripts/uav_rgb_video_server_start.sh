#!/usr/bin/env bash
set -eo pipefail

ROOT="${UAV_RGB_VIDEO_ROOT:-/home/elf/dataset_bags/rgb}"
PORT="${UAV_RGB_VIDEO_PORT:-8090}"
LOG_FILE="${UAV_RGB_VIDEO_LOG_FILE:-/tmp/uav_rgb_video_server.log}"
PID_FILE="${UAV_RGB_VIDEO_PID_FILE:-/tmp/uav_rgb_video_server.pid}"

mkdir -p "$ROOT"

if [ -f "$PID_FILE" ]; then
  old_pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  if [ -n "$old_pid" ] && kill -0 "$old_pid" 2>/dev/null; then
    echo "uav_rgb_video_server already running: pid=$old_pid url=http://0.0.0.0:$PORT/"
    exit 0
  fi
fi

setsid bash -c '
  cd "$1"
  exec python3 -m http.server "$2" --bind 0.0.0.0
' bash "$ROOT" "$PORT" >"$LOG_FILE" 2>&1 &

pid="$!"
echo "$pid" > "$PID_FILE"
echo "uav_rgb_video_server started: pid=$pid root=$ROOT port=$PORT log=$LOG_FILE"
echo "open: http://192.168.0.232:$PORT/"
echo "or:   http://192.168.110.150:$PORT/"
