#!/bin/bash
# Record Livox lidar, IMU, and FAST-LIO odometry for later inspection.
# Bags stay on the Pi host under /bags and are pruned to a fixed size.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /ws_livox/install/setup.bash
source /ws_fastlio/install/setup.bash

BAG_ROOT="${LIO_BAG_DIR:-/bags}"
MAX_BYTES="${LIO_BAG_MAX_BYTES:-4294967296}"
SEGMENT_SEC="${LIO_BAG_SEGMENT_SEC:-60}"

mkdir -p "$BAG_ROOT"

prune_bags() {
  local used oldest
  used=$(du -sb "$BAG_ROOT" 2>/dev/null | awk '{print $1}')
  used=${used:-0}
  while [ "$used" -gt "$MAX_BYTES" ]; do
    oldest=$(ls -1dt "$BAG_ROOT"/lio_* 2>/dev/null | tail -n 1 || true)
    if [ -z "$oldest" ]; then
      break
    fi
    # Keep the bag currently being written.
    if [ -n "${CURRENT_BAG:-}" ] && [ "$oldest" = "$CURRENT_BAG" ]; then
      break
    fi
    rm -rf "$oldest"
    used=$(du -sb "$BAG_ROOT" 2>/dev/null | awk '{print $1}')
    used=${used:-0}
  done
}

for _ in $(seq 1 40); do
  if ros2 topic list 2>/dev/null | grep -qx /livox/lidar; then
    break
  fi
  sleep 0.5
done

echo "[record] writing lidar bags to $BAG_ROOT, cap ${MAX_BYTES} bytes" 

REC_PID=""
stop_record() {
  if [ -n "$REC_PID" ]; then
    kill -INT "$REC_PID" 2>/dev/null || true
    wait "$REC_PID" 2>/dev/null || true
  fi
  exit 0
}
trap stop_record TERM INT

while true; do
  prune_bags
  stamp=$(date +%Y%m%d_%H%M%S)
  CURRENT_BAG="$BAG_ROOT/lio_$stamp"
  ros2 bag record -o "$CURRENT_BAG" /livox/lidar /livox/imu /Odometry &
  REC_PID=$!
  sleep "$SEGMENT_SEC" &
  SLEEP_PID=$!
  wait "$SLEEP_PID" || true
  kill -INT "$REC_PID" 2>/dev/null || true
  wait "$REC_PID" 2>/dev/null || true
  REC_PID=""
done
