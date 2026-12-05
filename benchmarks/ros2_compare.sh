#!/usr/bin/env bash
# 同一发布负载下对比自研 ros2_source 和 rosbag2 mcap 录制。
# 先在 Jazzy 环境 source /opt/ros/jazzy/setup.bash，再运行本脚本。
# 两边各起一次相同的 bench 发布者（同 topic、payload、速率和时长），先自研后 rosbag2；
# 单 topic 校验用各自那次的发布总数，realistic 校验用固定的 per-topic 合成计数。
# 停止耗时口径不同：自研是 runtime.stop() 到 metadata.yaml 写完，rosbag2 是 SIGINT 到
# 进程退出。表格只记录各自收尾时间，不能算倍数；数字也不能跨机器或文件系统比较。
# -e 任一命令失败即退出；-u 捕获未定义变量；pipefail 让管道中间段的失败也生效。
set -euo pipefail
# 开启 job control：每个后台 job 成为独立进程组的组长，清理时 kill -- -PID 才能
# 命中整棵 timeout/rosbag2 进程树；否则负 PID 不是有效进程组，杀不到子进程。
set -m

# 退出码约定：2 是参数或环境不满足，1 是运行或校验失败，0 表示对比通过。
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
# 默认负载是 benchmarks/README.md 的单 topic 对照：1 KiB、2 kHz、5 秒。
PAYLOAD=${4:-1024}
RATE=${5:-2000}
DURATION=${6:-5}
WAIT=${7:-10}
# PROFILE 选 single（单 topic）或 realistic（ros2_bench 的 10 topic 画像）；
# ALLOW_DROP=1 把丢包降级为警告；TOPIC 带 $$ 避免并行运行或残留节点串扰。
PROFILE=${PROFILE:-single}
ALLOW_DROP=${ALLOW_DROP:-0}
TOPIC=${TOPIC:-/bench/ros2_$$}
REALISTIC_TOPICS=()
# 录制窗口覆盖发布端最长等待加负载时长，避免发现慢时录制先停。
# 只用于自研路径：recorder 内部 sleep 这么久后主动 stop；rosbag2 持续录到 SIGINT。
RECORD_SECONDS=$(awk -v w="$WAIT" -v d="$DURATION" 'BEGIN { printf "%d", w + d + 5 }')

# ros2 命令存在即认为 ROS 环境已 source；后续 rosbag2 调用依赖同一环境。
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 not found. Source /opt/ros/jazzy/setup.bash first." >&2
  exit 2
fi
# bench 和模块必须已由 Jazzy 构建产出；模块是运行时 dlopen 的 .so 路径。
if [[ ! -x "$BENCH" ]]; then
  echo "benchmark binary not found: $BENCH" >&2
  exit 2
fi
if [[ ! -f "$MODULE" ]]; then
  echo "ros2 source module not found: $MODULE" >&2
  exit 2
fi
if [[ "$PROFILE" == "realistic" ]]; then
  # topic 列表直接问 benchmark 二进制要，脚本不再复制一份；空列表说明版本不匹配。
  mapfile -t REALISTIC_TOPICS < <("$BENCH" list-topics)
  if [[ ${#REALISTIC_TOPICS[@]} -eq 0 ]]; then
    echo "realistic profile returned no topics" >&2
    exit 2
  fi
fi

# 输出目录整体重建。路径由调用者提供，脚本会删除其中已有内容。
rm -rf "$OUT"
mkdir -p "$OUT"

# CURRENT_PID 是当前录制器（timeout 或 ros2 bag record），WATCHDOG_PID 是 stop_process
# 里负责超时升级的子 shell。退出时按进程组清理，避免留下后台 ROS 节点。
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
# EXIT 覆盖正常结束和 set -e 退出，INT/TERM 覆盖 Ctrl-C 和外部终止。
trap cleanup EXIT INT TERM

# 从一行空白分隔的 key=value 输出里取某个 key 的值；值本身不含空白。
field() {
  local prefix=$1
  local text=$2
  awk -v p="$prefix=" '{ for (i = 1; i <= NF; ++i) if (index($i, p) == 1) { print substr($i, length(p) + 1); exit } }' <<<"$text"
}

# stop_process 通过全局变量回传结果：STOP_NS 是墙钟纳秒，STOP_STATUS 是退出码。
STOP_NS=0
STOP_STATUS=0

# 请求 rosbag2 停止并计时。口径：从发出 SIGINT 到 wait 返回（rosbag2 已 flush、
# 写完 metadata.yaml 并退出）的墙钟时间，不是只测信号往返。
# 超时阶梯：SIGINT 后 15 秒未退发 SIGTERM，再 5 秒未退发 SIGKILL，防止挂死。
# 返回 1 只表示进程已提前退出（kill -0 失败，bag 可能不完整）或发信号失败；
# 正常走到 wait 就返回 0，实际退出码由 STOP_STATUS 带回。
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
  # 超时阶梯在后台子 shell 里执行；wait 先返回时下面会杀掉它。
  (
    sleep 15
    kill -TERM "$pid" 2>/dev/null || true
    sleep 5
    kill -KILL "$pid" 2>/dev/null || true
  ) &
  local watchdog=$!
  WATCHDOG_PID=$watchdog
  local status=0
  # wait 返回时 rosbag2 已退出，end 在 wait 之后取，包含调度唤醒的少量开销。
  wait "$pid" || status=$?
  local end
  end=$(date +%s%N)
  # 取消 watchdog，并回收它的进程组。
  kill -- -"$watchdog" 2>/dev/null || kill "$watchdog" 2>/dev/null || true
  wait "$watchdog" 2>/dev/null || true
  WATCHDOG_PID=""
  STOP_NS=$((end - start))
  STOP_STATUS=$status
  return 0
}

# 溯源信息写入 env.txt：时间、git 描述、bench/模块/脚本的 SHA-256、profile、构建
# 类型、编译器、RMW、CPU 数、内核和 uptime。比较前先确认 SHA、构建类型、RMW 和
# 机器一致；date/uptime 只用于定位是哪次运行。
# CMakeCache 的位置假设 bench 在 <build>/plugins/ros2_jazzy/；找不到时记 unknown。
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

  echo "ros_distro=${ROS_DISTRO:-unknown}"
  echo "order=${ORDER:-ours-first}"
  echo "storage_config=${STORAGE_CONFIG:-default}"
  echo "cache_bytes=${CACHE_BYTES:-default}"
  echo "verify_payload=${VERIFY_PAYLOAD:-0}"
  echo "build_type=${build_type:-unknown}"
  echo "compiler=$(c++ --version 2>/dev/null | head -1)"
  echo "rmw=${RMW_IMPLEMENTATION:-default}"
  echo "cpus=$(nproc)"
  echo "uname=$(uname -sr)"
  echo "uptime=$(uptime -p 2>/dev/null || true)"
} >"$OUT/env.txt"
cat "$OUT/env.txt"

# 发布端两种模式共用同一个二进制：先等订阅者全部就绪，再按固定时长和速率发布。
run_publisher() {
  if [[ "$PROFILE" == "realistic" ]]; then
    "$BENCH" publish-realistic "$DURATION" "$WAIT"
  else
    "$BENCH" publish "$TOPIC" "$PAYLOAD" "$RATE" "$DURATION" "$WAIT"
  fi
}

# 自研路径：先启动录制器（允许 topic 晚出现），再启动发布者。
# timeout = 录制窗口 + 30 秒，只防挂死；正常时录制器在窗口结束、stop 完成后自行退出。
# 发布者失败时杀掉录制器进程组，避免空转。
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
  # wait 用 || 捕获退出码：set -e 下仍要先打印错误日志再返回失败。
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

# rosbag2 路径：与自研同 topic、同发布程序、同 payload/速率/时长，-s mcap 对齐输出格式。
# 公平性还要求 QoS 一致：发布端和自研订阅显式 reliable depth 10，rosbag2 用默认
# 订阅 QoS（同为 reliable depth 10，见 benchmarks/README.md 方法节）；
# 否则丢包差异不能归因于录制器。
# rosbag2 在独立进程组里跑，stdout/stderr 合并到 rosbag2.rec（Jazzy 的进度日志走 stderr）。
# --disable-keyboard-controls：脚本不提供键盘输入，关闭键盘控制后只通过 SIGINT 停止。
run_rosbag2() {
  local dir="$OUT/rosbag2"
  rm -rf "$dir"
  local -a record_flags=(--disable-keyboard-controls)
  local -a topic_flags=(--topics)
  local -a storage_flags=()
  if [[ -n "${STORAGE_CONFIG:-}" ]]; then
    storage_flags+=(--storage-config-file "$STORAGE_CONFIG")
  fi
  if [[ -n "${CACHE_BYTES:-}" ]]; then
    storage_flags+=(--max-cache-size "$CACHE_BYTES")
  fi
  if [[ "${ROS_DISTRO:-}" == "humble" ]]; then
    record_flags=()
    topic_flags=()
  fi
  if [[ "$PROFILE" == "realistic" ]]; then
    ros2 bag record -s mcap "${storage_flags[@]}" "${record_flags[@]}" -o "$dir" \
      "${topic_flags[@]}" "${REALISTIC_TOPICS[@]}" >"$OUT/rosbag2.rec" 2>&1 &
  else
    ros2 bag record -s mcap "${storage_flags[@]}" "${record_flags[@]}" -o "$dir" "${topic_flags[@]}" "$TOPIC" \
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
  # 发布结束后再空闲 2 秒，给 DDS 队列和 rosbag2 接收侧留出排空时间；
  # 自研路径停止时也处于自己的空闲尾段，但两边停止计时的边界仍不同。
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
  # ros2 bag info 同时给出总消息数和 per-topic Count，是后面表格和校验的数据源。
  if ! ros2 bag info "$dir" >"$OUT/rosbag2.info" 2>&1; then
    cat "$OUT/rosbag2.info" >&2
    CURRENT_PID=""
    return 1
  fi
  # 停止结果落盘，主流程从这里取 rosbag2 的 stop_ms。
  echo "rosbag2 stop_ns=$STOP_NS status=$STOP_STATUS" >"$OUT/rosbag2.stop"
  cat "$OUT/rosbag2.pub" "$OUT/rosbag2.info" "$OUT/rosbag2.stop"
  CURRENT_PID=""
}

if [[ "$PROFILE" == "realistic" ]]; then
  echo "=== ours: realistic 10-topic profile for ${DURATION}s, window ${RECORD_SECONDS}s ==="
else
  echo "=== ours: ${PAYLOAD} bytes at ${RATE} Hz for ${DURATION}s, window ${RECORD_SECONDS}s ==="
fi
if [[ "${ORDER:-ours-first}" == "rosbag2-first" ]]; then
  run_rosbag2
  run_ours
else
  run_ours
  echo "=== rosbag2: same load ==="
  run_rosbag2
fi

# 从两边日志取总量行；缺任何一行都说明发布者或录制器没有正常跑完。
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
# ours 的计数由 bench 直接打印；rosbag2 的录制数来自 ros2 bag info 的 Messages 行。
# rosbag2 的 MCAP 大小取输出目录里第一个 .mcap（本轮只产生一个），session 大小含 metadata。
rosbag2_recorded=$(awk '/^Messages:/ { print $2; exit }' "$OUT/rosbag2.info")
rosbag2_file_bytes=$(find "$OUT/rosbag2" -name '*.mcap' -printf '%s\n' | head -1 || true)
rosbag2_session_bytes=$(du -sb "$OUT/rosbag2" | cut -f1)

# realistic 画像才有 publisher_topic 行，逐 topic 核对 ours 和 bag 的录制数。
# 参考值是 ours 那次发布打印的 per-topic 计数：合成负载的速率和时长固定，逐 topic
# 计数可复现，因此两边都要求录满同一份数字；单 topic 模式见下面的总量校验。
# ALLOW_DROP=1 时"录到 0 条"和"少于发布"只 warn，不触发失败退出，其余校验照常；
# 默认 0 时两者都是失败。无论哪种模式，计数都会写进表格的 rec/drop 列。
if grep -q '^publisher_topic ' "$OUT/ours.pub"; then
  declare -A pub_counts ours_counts bag_counts
  while read -r _ topic count _; do
    pub_counts[$topic]=$count
  done < <(grep '^publisher_topic ' "$OUT/ours.pub")
  while read -r _ topic count; do
    ours_counts[$topic]=$count
  done < <(grep '^ours_topic ' "$OUT/ours.rec")
  # ros2 bag info 的每行形如 "Topic: /x | ... | Count: 12 | ..."。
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

if [[ "$PROFILE" == "single" && "${VERIFY_PAYLOAD:-0}" == "1" ]]; then
  "$BENCH" verify-single "$OUT/ours" "$TOPIC" "$PAYLOAD" "$ours_published" > "$OUT/ours.verify"
  "$BENCH" verify-single "$OUT/rosbag2" "$TOPIC" "$PAYLOAD" "$rosbag2_published" > "$OUT/rosbag2.verify"
  cat "$OUT/ours.verify" "$OUT/rosbag2.verify"
fi

# 总量校验两种模式都执行；单 topic 模式没有 per-topic 行，只靠这里兜底。
# 任一方没有发布或没有录制都失败；ALLOW_DROP=0 时还要求每一方自己的
# published == recorded。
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

# 表头：pub/rec/drop 是各方自己的计数，sec 与 msg/s、MiB/s 按发布端统计；
# mcap/session 是落盘字节，stop_ms 是各自口径的停止耗时，不能横向比较。
# ours 的 stop_ns 由 bench 内部测量（runtime.stop 到 metadata 写完），
# rosbag2 的 stop_ns 由 stop_process 测量（SIGINT 到进程退出）。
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
# 原始日志留在输出目录，env.txt 和 .pub/.rec/.err 可复核表格里的每个数字。
echo "raw logs: $OUT"
