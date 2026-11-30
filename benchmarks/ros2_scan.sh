#!/usr/bin/env bash
# A screening scan, not a statistically confirmed maximum-throughput claim.
set -euo pipefail
if [[ $# -lt 2 ]]; then
  echo 'usage: ros2_scan.sh <build-dir> <new-output-dir> [duration-s=60]' >&2
  exit 2
fi
BUILD=$1
OUT=$2
DURATION=${3:-60}
if [[ -e "$OUT" ]]; then echo 'output must be new' >&2; exit 2; fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
SCRIPT_DIR=$(cd -- "$(dirname -- "$0")" && pwd)
cat > "$OUT/storage.yaml" <<'YAML'
chunkSize: 1048576
compression: None
noChunkCRC: false
noSummaryCRC: false
noMessageIndex: false
noChunkIndex: false
noSummary: false
noChunking: false
YAML
export STORAGE_CONFIG="$OUT/storage.yaml"
# rosbag2's cache is double buffered; 32 MiB per buffer is about 64 MiB total.
# Recorder's budget counts queued payload only, so this is not exact RSS parity.
export CACHE_BYTES=33554432
export VERIFY_PAYLOAD=1
export PROFILE=single
export ALLOW_DROP=1
index=0
for rate in 2000 4000 8000; do
  export ORDER=ours-first
  if (( index % 2 == 1 )); then export ORDER=rosbag2-first; fi
  bash "$SCRIPT_DIR/ros2_compare.sh" \
    "$BUILD/plugins/ros2_jazzy/robot_mcap_ros2_bench" \
    "$BUILD/plugins/ros2_jazzy/librobot_mcap_ros2_source.so" \
    "$OUT/rate-$rate" 65536 "$rate" "$DURATION" 5 > "$OUT/rate-$rate.log" 2>&1
  echo "completed rate=$rate duration=$DURATION"
  index=$((index + 1))
done
