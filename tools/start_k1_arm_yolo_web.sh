#!/usr/bin/env bash
set -euo pipefail

ROOT="${EDGE_AI_ROBOT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
PORT="${ARM_D435_WEB_PORT:-8766}"
WEB_DIR="${ARM_D435_WEB_DIR:-$ROOT/outputs/k1_yolo_web}"
REALSENSE_PYTHON="${REALSENSE_PYTHON:-$HOME/.local/realsense2-2.55.1/lib/python3.12/site-packages}"

source /opt/ros/humble/setup.bash
if [[ -f "$ROOT/install/setup.bash" ]]; then
  source "$ROOT/install/setup.bash"
fi

cd "$ROOT"
mkdir -p "$WEB_DIR"
cp tools/arm_d435_web_viewer.html "$WEB_DIR/index.html"

pkill -f run_d435_block_rviz_tracker.py 2>/dev/null || true
pkill -f "http.server $PORT" 2>/dev/null || true

nohup env \
  PYTHONPATH="$REALSENSE_PYTHON:${PYTHONPATH:-}" \
  ARM_D435_PROVIDER="${ARM_D435_PROVIDER:-cpu}" \
  ARM_D435_DISPLAY="${ARM_D435_DISPLAY:-0}" \
  ARM_D435_WEB_DIR="$WEB_DIR" \
  python3 tools/run_d435_block_rviz_tracker.py \
  > "$WEB_DIR/tracker.log" 2>&1 < /dev/null &
echo "$!" > "$WEB_DIR/tracker.pid"

nohup python3 -m http.server "$PORT" --bind 0.0.0.0 --directory "$WEB_DIR" \
  > "$WEB_DIR/http.log" 2>&1 < /dev/null &
echo "$!" > "$WEB_DIR/http.pid"

echo "K1 YOLO web viewer: http://$(hostname -I | awk '{print $1}'):$PORT/"
