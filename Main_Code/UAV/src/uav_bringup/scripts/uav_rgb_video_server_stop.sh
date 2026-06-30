#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_RGB_VIDEO_PID_FILE:-/tmp/uav_rgb_video_server.pid}"

if [ ! -f "$PID_FILE" ]; then
  pkill -f "python3 -m http.server .*8090" 2>/dev/null || true
  echo "uav_rgb_video_server stopped or was not running"
  exit 0
fi

pid="$(cat "$PID_FILE" 2>/dev/null || true)"
if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
  kill "$pid" 2>/dev/null || true
fi
rm -f "$PID_FILE"
pkill -f "python3 -m http.server .*8090" 2>/dev/null || true
echo "uav_rgb_video_server stopped"
