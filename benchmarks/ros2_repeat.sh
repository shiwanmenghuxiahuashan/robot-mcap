#!/usr/bin/env bash
# Repeat matched loads with alternating recorder order; retain every run's logs.
set -euo pipefail
if [[ $# -lt 2 ]]; then
  echo "usage: ros2_repeat.sh <build-dir> <new-output-dir> [rounds=5]" >&2
  exit 2
fi
BUILD=$1
OUT=$2
ROUNDS=${3:-5}
if [[ -e "$OUT" ]]; then
  echo "output directory already exists: $OUT" >&2
  exit 2
fi
mkdir -p "$OUT"
SCRIPT_DIR=$(cd -- "$(dirname -- "$0")" && pwd)
for ((round = 1; round <= ROUNDS; round++)); do
  export ORDER=ours-first
  if (( round % 2 == 0 )); then export ORDER=rosbag2-first; fi
  for load in large realistic; do
    export PROFILE=single
    if [[ "$load" == realistic ]]; then export PROFILE=realistic; fi
    ALLOW_DROP=1 bash "$SCRIPT_DIR/ros2_compare.sh" \
      "$BUILD/plugins/ros2_jazzy/robot_mcap_ros2_bench" \
      "$BUILD/plugins/ros2_jazzy/librobot_mcap_ros2_source.so" \
      "$OUT/$load-$round" 65536 2000 5 3 > "$OUT/$load-$round.log" 2>&1
    echo "completed $load-$round"
  done
done
