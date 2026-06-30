#!/usr/bin/env bash
set -eo pipefail

LOG_FILE="${UAV_LIDAR_DRIVER_LOG_FILE:-/tmp/bluesea_uart.log}"
PID_FILE="${UAV_LIDAR_DRIVER_PID_FILE:-/tmp/bluesea_uart.pid}"
WS=/home/elf/ros2_ws
SRC_PARAM="$WS/src/bluesea-ros2/bluesea-ros2/params/uart_lidar.yaml"
RUNTIME_PARAM=/tmp/bluesea_uart_lidar.yaml

/home/elf/ros2_ws/src/uav_bringup/scripts/uav_lidar_driver_stop.sh >/tmp/uav_lidar_driver_start_cleanup.log 2>&1 || true

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

cp "$SRC_PARAM" "$RUNTIME_PARAM"
python3 - <<'PY'
from pathlib import Path
p = Path("/tmp/bluesea_uart_lidar.yaml")
s = p.read_text()
s = s.replace('frame_id: "map"', 'frame_id: "uav/lidar_link"')
s = s.replace('scan_topic: "scan"', 'scan_topic: "/uav/lidar/scan"')
s = s.replace('cloud_topic: "cloud"', 'cloud_topic: "/uav/lidar/cloud"')
s = s.replace('port: "/dev/ttyUSB0"', 'port: "/dev/ttyUSB0"')
p.write_text(s)
PY

nohup ros2 run bluesea2 bluesea2_node --ros-args --params-file "$RUNTIME_PARAM" \
  >"$LOG_FILE" 2>&1 &

pid="$!"
echo "$pid" > "$PID_FILE"
echo "uav_lidar_driver started: pid=$pid log=$LOG_FILE port=/dev/ttyUSB0 frame_id=uav/lidar_link scan_topic=/uav/lidar/scan"
