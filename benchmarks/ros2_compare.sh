#!/usr/bin/env bash
# 同一发布负载下对比自研 ros2_source 和 rosbag2 mcap 录制。
# 先在 Jazzy 环境 source /opt/ros/jazzy/setup.bash，再运行本脚本。
set -euo pipefail
set -m

if [[ $# -lt 3 ]]; then
  cat >&2 <<'EOF'
usage: ros2_compare.sh <ros2_bench> <ros2_source_module> <output_dir> [payload_bytes] [rate_hz] [duration_s] [wait_s]
       PROFILE=realistic bash ros2_compare.sh <ros2_bench> <ros2_source_module> <output_dir> "" "" [duration_s] [wait_s]
       ALLOW_DROP=1 lets a run with drops print the table and exit 0.
EOF
  exit 2
fi

BENCH=$1
MODULE=$2
OUT=$3
PAYLOAD=${4:-1024}
RATE=${5:-2000}
DURATION=${6:-5}
WAIT=${7:-10}
PROFILE=${PROFILE:-single}
ALLOW_DROP=${ALLOW_DROP:-0}
TOPIC=${TOPIC:-/bench/ros2_$$}
REALISTIC_TOPICS=()
# 录制窗口覆盖发布端最长等待加负载时长，避免发现慢时录制先停。
RECORD_SECONDS=$(awk -v w="$WAIT" -v d="$DURATION" 'BEGIN { printf "%d", w + d + 5 }')

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 not found. Source /opt/ros/jazzy/setup.bash first." >&2
  exit 2
fi
if [[ ! -x "$BENCH" ]]; then
  echo "benchmark binary not found: $BENCH" >&2
  exit 2
fi
if [[ ! -f "$MODULE" ]]; then
  echo "ros2 source module not found: $MODULE" >&2
  exit 2
fi
if [[ "$PROFILE" == "realistic" ]]; then
  mapfile -t REALISTIC_TOPICS < <("$BENCH" list-topics)
  if [[ ${#REALISTIC_TOPICS[@]} -eq 0 ]]; then
    echo "realistic profile returned no topics" >&2
    exit 2
  fi
fi

rm -rf "$OUT"
mkdir -p "$OUT"

CURRENT_PID=""
WATCHDOG_PID=""
cleanup() {
  local pid
  for pid in "$CURRENT_PID" "$WATCHDOG_PID"; do
    if [[ -n "$pid" ]]; then
      kill -- -"$pid" 2>/dev/null || kill "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT INT TERM

field() {
  local prefix=$1
  local text=$2
  awk -v p="$prefix=" '{ for (i = 1; i <= NF; ++i) if (index($i, p) == 1) { print substr($i, length(p) + 1); exit } }' <<<"$text"
}

STOP_NS=0
STOP_STATUS=0

stop_process() {
  local pid=$1
  if ! kill -0 "$pid" 2>/dev/null; then
    STOP_STATUS=127
    return 1
  fi
  local start
  start=$(date +%s%N)
  if ! kill -INT "$pid" 2>/dev/null; then
    STOP_STATUS=1
    return 1
  fi
  (
    sleep 15
    kill -TERM "$pid" 2>/dev/null || true
    sleep 5
    kill -KILL "$pid" 2>/dev/null || true
  ) &
  local watchdog=$!
  WATCHDOG_PID=$watchdog
  local status=0
  wait "$pid" || status=$?
  local end
  end=$(date +%s%N)
  kill -- -"$watchdog" 2>/dev/null || kill "$watchdog" 2>/dev/null || true
  wait "$watchdog" 2>/dev/null || true
  WATCHDOG_PID=""
  STOP_NS=$((end - start))
  STOP_STATUS=$status
  return 0
}

cache="$(dirname "$BENCH")/../../CMakeCache.txt"
build_type=$(grep '^CMAKE_BUILD_TYPE:' "$cache" 2>/dev/null | cut -d= -f2 || true)
bench_sha=$(sha256sum "$BENCH" 2>/dev/null | cut -d' ' -f1 || true)
module_sha=$(sha256sum "$MODULE" 2>/dev/null | cut -d' ' -f1 || true)
script_sha=$(sha256sum "$0" 2>/dev/null | cut -d' ' -f1 || true)
{
  echo "date=$(date -Is)"
  echo "git=$(git -C "$(dirname "$BENCH")" describe --always --dirty 2>/dev/null || echo unknown)"
  echo "bench_sha256=${bench_sha:-unknown}"
  echo "module_sha256=${module_sha:-unknown}"
  echo "script_sha256=${script_sha:-unknown}"
  echo "profile=$PROFILE"
  echo "build_type=${build_type:-unknown}"
  echo "compiler=$(c++ --version 2>/dev/null | head -1)"
  echo "rmw=${RMW_IMPLEMENTATION:-default}"
  echo "cpus=$(nproc)"
  echo "uname=$(uname -sr)"
  echo "uptime=$(uptime -p 2>/dev/null || true)"
} >"$OUT/env.txt"
cat "$OUT/env.txt"

run_publisher() {
  if [[ "$PROFILE" == "realistic" ]]; then
    "$BENCH" publish-realistic "$DURATION" "$WAIT"
  else
    "$BENCH" publish "$TOPIC" "$PAYLOAD" "$RATE" "$DURATION" "$WAIT"
  fi
}

run_ours() {
  local dir="$OUT/ours"
  if [[ "$PROFILE" == "realistic" ]]; then
    timeout $((RECORD_SECONDS + 30)) "$BENCH" record-ours-realistic "$MODULE" "$dir" \
      "$RECORD_SECONDS" >"$OUT/ours.rec" 2>"$OUT/ours.err" &
  else
    timeout $((RECORD_SECONDS + 30)) "$BENCH" record-ours "$MODULE" "$dir" "$TOPIC" \
      "$RECORD_SECONDS" >"$OUT/ours.rec" 2>"$OUT/ours.err" &
  fi
  local recorder=$!
  CURRENT_PID=$recorder
  if ! run_publisher >"$OUT/ours.pub" 2>"$OUT/ours.pub.err"; then
    cat "$OUT/ours.pub.err" "$OUT/ours.err" >&2
    kill -- -"$recorder" 2>/dev/null || kill "$recorder" 2>/dev/null || true
    wait "$recorder" 2>/dev/null || true
    CURRENT_PID=""
    return 1
  fi
  local recorder_status=0
  wait "$recorder" || recorder_status=$?
  if (( recorder_status != 0 )); then
    echo "ours recorder exited with status $recorder_status" >&2
    cat "$OUT/ours.err" >&2
    CURRENT_PID=""
    return 1
  fi
  CURRENT_PID=""
  cat "$OUT/ours.pub" "$OUT/ours.rec"
}

run_rosbag2() {
  local dir="$OUT/rosbag2"
  rm -rf "$dir"
  if [[ "$PROFILE" == "realistic" ]]; then
    ros2 bag record -s mcap --disable-keyboard-controls -o "$dir" \
      --topics "${REALISTIC_TOPICS[@]}" >"$OUT/rosbag2.rec" 2>&1 &
  else
    ros2 bag record -s mcap --disable-keyboard-controls -o "$dir" --topics "$TOPIC" \
      >"$OUT/rosbag2.rec" 2>&1 &
  fi
  local recorder=$!
  CURRENT_PID=$recorder
  if ! run_publisher >"$OUT/rosbag2.pub" 2>"$OUT/rosbag2.pub.err"; then
    cat "$OUT/rosbag2.pub.err" "$OUT/rosbag2.rec" >&2
    stop_process "$recorder" >/dev/null 2>&1 || true
    CURRENT_PID=""
    return 1
  fi
  sleep 2
  if ! stop_process "$recorder"; then
    echo "rosbag2 recorder was not running at stop time; bag may be incomplete" >&2
    CURRENT_PID=""
    return 1
  fi
  if (( STOP_STATUS != 0 )); then
    echo "rosbag2 recorder exited with status $STOP_STATUS" >&2
    CURRENT_PID=""
    return 1
  fi
  if ! ros2 bag info "$dir" >"$OUT/rosbag2.info" 2>&1; then
    cat "$OUT/rosbag2.info" >&2
    CURRENT_PID=""
    return 1
  fi
  echo "rosbag2 stop_ns=$STOP_NS status=$STOP_STATUS" >"$OUT/rosbag2.stop"
  cat "$OUT/rosbag2.pub" "$OUT/rosbag2.info" "$OUT/rosbag2.stop"
  CURRENT_PID=""
}

if [[ "$PROFILE" == "realistic" ]]; then
  echo "=== ours: realistic 10-topic profile for ${DURATION}s, window ${RECORD_SECONDS}s ==="
else
  echo "=== ours: ${PAYLOAD} bytes at ${RATE} Hz for ${DURATION}s, window ${RECORD_SECONDS}s ==="
fi
run_ours

echo "=== rosbag2: same load ==="
run_rosbag2

ours_pub=$(grep '^publisher ' "$OUT/ours.pub" | head -1)
ours_rec=$(grep '^ours ' "$OUT/ours.rec" | head -1)
rosbag2_pub=$(grep '^publisher ' "$OUT/rosbag2.pub" | head -1)
rosbag2_stop=$(cat "$OUT/rosbag2.stop")
rosbag2_stop_ns=$(field stop_ns "$rosbag2_stop")

if [[ -z "$ours_pub" || -z "$ours_rec" || -z "$rosbag2_pub" || -z "$rosbag2_stop_ns" ]]; then
  echo "missing benchmark output" >&2
  exit 1
fi

ours_published=$(field published "$ours_pub")
ours_pub_bytes=$(field bytes "$ours_pub")
ours_pub_ns=$(field elapsed_ns "$ours_pub")
ours_recorded=$(field recorded "$ours_rec")
ours_file_bytes=$(field file_bytes "$ours_rec")
ours_session_bytes=$(field session_bytes "$ours_rec")
ours_stop_ns=$(field stop_ns "$ours_rec")

rosbag2_published=$(field published "$rosbag2_pub")
rosbag2_pub_bytes=$(field bytes "$rosbag2_pub")
rosbag2_pub_ns=$(field elapsed_ns "$rosbag2_pub")
rosbag2_recorded=$(awk '/^Messages:/ { print $2; exit }' "$OUT/rosbag2.info")
rosbag2_file_bytes=$(find "$OUT/rosbag2" -name '*.mcap' -printf '%s\n' | head -1 || true)
rosbag2_session_bytes=$(du -sb "$OUT/rosbag2" | cut -f1)

if grep -q '^publisher_topic ' "$OUT/ours.pub"; then
  declare -A pub_counts ours_counts bag_counts
  while read -r _ topic count _; do
    pub_counts[$topic]=$count
  done < <(grep '^publisher_topic ' "$OUT/ours.pub")
  while read -r _ topic count; do
    ours_counts[$topic]=$count
  done < <(grep '^ours_topic ' "$OUT/ours.rec")
  while read -r topic count; do
    bag_counts[$topic]=$count
  done < <(sed -n 's/.*Topic: \([^ ]*\).*Count: \([0-9]*\).*/\1 \2/p' "$OUT/rosbag2.info")
  for topic in "${!pub_counts[@]}"; do
    ours=${ours_counts[$topic]:-0}
    bag=${bag_counts[$topic]:-0}
    if (( ours <= 0 || bag <= 0 )); then
      if [[ "$ALLOW_DROP" == "1" ]]; then
        echo "warning: topic $topic recorded ours=$ours bag=$bag" >&2
      else
        echo "topic $topic recorded no messages" >&2
        exit 1
      fi
    fi
    if [[ "$ALLOW_DROP" != "1" ]] &&
        (( ours != pub_counts[$topic] || bag != pub_counts[$topic] )); then
      echo "topic $topic count mismatch" >&2
      exit 1
    fi
  done
fi

if [[ -z "$ours_file_bytes" || -z "$rosbag2_file_bytes" || -z "$rosbag2_recorded" ]]; then
  echo "missing recorded file or count" >&2
  exit 1
fi
if (( ours_published <= 0 || rosbag2_published <= 0 )); then
  echo "publisher produced no messages" >&2
  exit 1
fi
if (( ours_recorded <= 0 || rosbag2_recorded <= 0 )); then
  echo "recorder produced no messages" >&2
  exit 1
fi
if [[ "$ALLOW_DROP" != "1" ]]; then
  if (( ours_published != ours_recorded )); then
    echo "ours dropped $((ours_published - ours_recorded)) messages" >&2
    exit 1
  fi
  if (( rosbag2_published != rosbag2_recorded )); then
    echo "rosbag2 dropped $((rosbag2_published - rosbag2_recorded)) messages" >&2
    exit 1
  fi
fi

printf '\n%-8s %8s %8s %6s %7s %8s %8s %10s %10s %8s\n' \
  side pub rec drop sec msg/s MiB/s mcap session stop_ms
printf '%-8s %8s %8s %6s %7s %8s %8s %10s %10s %8s\n' \
  ours "$ours_published" "$ours_recorded" "$((ours_published - ours_recorded))" \
  "$(awk -v n="$ours_pub_ns" 'BEGIN { printf "%.3f", n / 1e9 }')" \
  "$(awk -v n="$ours_published" -v t="$ours_pub_ns" 'BEGIN { printf "%.1f", n / (t / 1e9) }')" \
  "$(awk -v b="$ours_pub_bytes" -v t="$ours_pub_ns" 'BEGIN { printf "%.2f", b / 1048576 / (t / 1e9) }')" \
  "$ours_file_bytes" "$ours_session_bytes" \
  "$(awk -v n="$ours_stop_ns" 'BEGIN { printf "%.1f", n / 1e6 }')"
printf '%-8s %8s %8s %6s %7s %8s %8s %10s %10s %8s\n' \
  rosbag2 "$rosbag2_published" "$rosbag2_recorded" "$((rosbag2_published - rosbag2_recorded))" \
  "$(awk -v n="$rosbag2_pub_ns" 'BEGIN { printf "%.3f", n / 1e9 }')" \
  "$(awk -v n="$rosbag2_published" -v t="$rosbag2_pub_ns" 'BEGIN { printf "%.1f", n / (t / 1e9) }')" \
  "$(awk -v b="$rosbag2_pub_bytes" -v t="$rosbag2_pub_ns" 'BEGIN { printf "%.2f", b / 1048576 / (t / 1e9) }')" \
  "$rosbag2_file_bytes" "$rosbag2_session_bytes" \
  "$(awk -v n="$rosbag2_stop_ns" 'BEGIN { printf "%.1f", n / 1e6 }')"

echo
echo "raw logs: $OUT"
