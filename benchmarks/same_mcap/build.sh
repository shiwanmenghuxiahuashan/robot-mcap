#!/usr/bin/env bash
# Build the unmodified Humble 0.15.16 plugin against a chosen MCAP checkout.
set -euo pipefail
if [[ $# != 3 ]]; then
  echo 'usage: build.sh <rosbag2-git-repo> <MCAP-include-dir> <new-output-dir>' >&2
  exit 2
fi
REPO=$(realpath "$1")
MCAP_INCLUDE=$(realpath "$2")
OUT=$3
if [[ -e "$OUT" ]]; then echo 'output must be new' >&2; exit 2; fi
mkdir -p "$OUT/source"
OUT=$(realpath "$OUT")
SCRIPT_DIR=$(cd -- "$(dirname -- "$0")" && pwd)
git -C "$REPO" archive 0.15.16 rosbag2_storage_mcap | tar -x -C "$OUT/source"
git -C "$REPO" rev-parse '0.15.16^{commit}' > "$OUT/rosbag2-commit.txt"
cmake -S "$SCRIPT_DIR" -B "$OUT/build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$OUT/install" \
  -DHUMBLE_MCAP_SOURCE="$OUT/source/rosbag2_storage_mcap" \
  -DMCAP_INCLUDE="$MCAP_INCLUDE"
cmake --build "$OUT/build" -j 4
cmake --install "$OUT/build"
printf 'Overlay prefix: %s\n' "$OUT/install"
