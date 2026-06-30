#!/usr/bin/env bash
set -euo pipefail

ROOT="${UAV_RGB_RECORD_OUT_ROOT:-/home/elf/dataset_bags/rgb}"
CONVERTER="/home/elf/ros2_ws/src/uav_bringup/scripts/uav_rgb_bag_to_mp4.sh"

bag=""
while IFS= read -r candidate; do
  if [ -s "$candidate/metadata.yaml" ]; then
    bag="$candidate"
    break
  fi
done < <(ls -td "$ROOT"/uav_rgb_* 2>/dev/null || true)

if [ -z "$bag" ]; then
  echo "no valid rgb bag found under $ROOT"
  echo "valid bag requires non-empty metadata.yaml; stop recorder normally before converting"
  exit 1
fi

echo "latest_valid_bag=$bag"
"$CONVERTER" "$bag"
echo "mp4=${bag}.mp4"
ls -lh "${bag}.mp4"
