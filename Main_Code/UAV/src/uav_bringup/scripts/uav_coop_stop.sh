#!/usr/bin/env bash
set -euo pipefail

PID_FILE="${UAV_COOP_PID:-/tmp/uav_coop_bringup.pid}"
MJPEG_PID_FILE="${UAV_COOP_MJPEG_PID:-/tmp/yolo_mjpeg_server.pid}"
mapfile -t PIDS < <(python3 - "$PID_FILE" <<'PY'
import os
import sys

pid_file = sys.argv[1]
needles = (
    'uav_coop_bringup.launch.py',
    'shared_map_rviz.launch.py',
    'orbbec_camera_node',
    't265_pose_node',
    'uav_t265_pose_node',
    't265_odom_bridge_node',
    'uav_t265_odom_bridge_node',
    'yolo_detector_node',
    'uav_yolo_detector_node',
    'yolo_annotator_node',
    'uav_yolo_annotator_node',
    'global_alignment_node',
    'uav_global_alignment_node',
    'shared_uav_pose_node',
    'uav_shared_pose_node',
    'rgbd_target_projection_node',
    'uav_rgbd_target_projection_node',
    'target_manager_node',
    'uav_target_manager_node',
    'rviz_status_marker_node',
    'uav_rviz_status_marker_node',
    'robot_state_publisher',
    'uav_robot_state_publisher',
    'static_transform_publisher',
    'rviz2',
    'yolo_mjpeg_server.py',
)

skip = {os.getpid(), os.getppid()}
pid = os.getppid()
while pid > 1:
    try:
        stat = open(f'/proc/{pid}/stat', encoding='utf-8').read().split()
        pid = int(stat[3])
    except OSError:
        break
    skip.add(pid)

matched = []
try:
    text = open(pid_file, encoding='utf-8').read().strip()
    if text:
        matched.append(int(text))
except (OSError, ValueError):
    pass

for name in os.listdir('/proc'):
    if not name.isdigit():
        continue
    pid = int(name)
    if pid in skip:
        continue
    try:
        raw = open(f'/proc/{pid}/cmdline', 'rb').read()
    except OSError:
        continue
    cmdline = raw.replace(b'\0', b' ').decode('utf-8', 'replace')
    if 'uav_coop_stop.sh' in cmdline:
        continue
    if any(needle in cmdline for needle in needles):
        matched.append(pid)

seen = set()
for pid in matched:
    if pid in seen:
        continue
    seen.add(pid)
    if os.path.exists(f'/proc/{pid}'):
        print(pid)
PY
)

if [ "${#PIDS[@]}" -eq 0 ]; then
  rm -f "$PID_FILE"
  rm -f "$MJPEG_PID_FILE"
  echo "uav_coop stopped: no matching processes"
  exit 0
fi

mapfile -t UNIQUE_PIDS < <(printf '%s\n' "${PIDS[@]}" | awk '!seen[$0]++')
for PID in "${UNIQUE_PIDS[@]}"; do
  kill "$PID" 2>/dev/null || true
done

sleep 3
for PID in "${UNIQUE_PIDS[@]}"; do
  if kill -0 "$PID" 2>/dev/null; then
    kill -9 "$PID" 2>/dev/null || true
  fi
done

rm -f "$PID_FILE"
rm -f "$MJPEG_PID_FILE"
echo "uav_coop stopped: ${#UNIQUE_PIDS[@]} process(es)"
