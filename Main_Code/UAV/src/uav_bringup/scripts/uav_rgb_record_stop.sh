#!/usr/bin/env bash
set -eo pipefail

PID_FILE="${UAV_RGB_RECORD_PID_FILE:-/tmp/uav_rgb_record.pid}"
BAG_FILE="${UAV_RGB_RECORD_BAG_FILE:-/tmp/uav_rgb_record_bag.txt}"
LOG_FILE="${UAV_RGB_RECORD_LOG_FILE:-/tmp/uav_rgb_record.log}"

if [ ! -f "$PID_FILE" ]; then
  echo "uav_rgb_record is not running: pid file not found"
  exit 0
fi

pid="$(cat "$PID_FILE" 2>/dev/null || true)"
bag_dir="$(cat "$BAG_FILE" 2>/dev/null || echo unknown)"

if [ -z "$pid" ] || ! kill -0 "$pid" 2>/dev/null; then
  rm -f "$PID_FILE"
  echo "uav_rgb_record is not running: stale pid=$pid bag=$bag_dir"
  exit 0
fi

echo "stopping uav_rgb_record: pid=$pid bag=$bag_dir"
kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true

for _ in $(seq 1 20); do
  if ! kill -0 "$pid" 2>/dev/null; then
    break
  fi
  sleep 0.5
done

if kill -0 "$pid" 2>/dev/null; then
  echo "warning: recorder did not stop after SIGINT; sending SIGTERM"
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  sleep 1
fi

rm -f "$PID_FILE"

echo "uav_rgb_record stopped"
echo "bag=$bag_dir"
echo "log=$LOG_FILE"
if [ -d "$bag_dir" ]; then
  du -sh "$bag_dir" 2>/dev/null || true
  find "$bag_dir" -maxdepth 1 -type f -printf '%f\n' 2>/dev/null | sort || true
fi
