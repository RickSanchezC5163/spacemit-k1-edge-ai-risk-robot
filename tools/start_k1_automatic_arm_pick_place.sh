#!/usr/bin/env bash
set -euo pipefail

ROOT="${EDGE_AI_ROBOT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
ARM_PORT="${ARM_PORT:-/dev/arm_hid}"
POINT_TOPIC="${POINT_TOPIC:-/detected_block/point}"
OUTPUT_DIR="${OUTPUT_DIR:-$ROOT/outputs/k1_automatic_arm_pick_place}"
MAX_TRIALS="${MAX_TRIALS:-0}"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  echo "ERROR: ROS2 Humble is not installed" >&2
  exit 2
fi

if [[ -f "$ROOT/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/install/setup.bash"
else
  echo "ERROR: missing $ROOT/install/setup.bash; build the workspace first" >&2
  exit 2
fi

cd "$ROOT"
python3 - <<'PY'
import importlib
for name in ("rclpy", "geometry_msgs.msg", "sensor_msgs.msg", "serial"):
    importlib.import_module(name)
PY
ros2 pkg prefix moveit_ros_move_group >/dev/null

if [[ ! -e "$ARM_PORT" ]]; then
  echo "ERROR: arm controller is missing: $ARM_PORT" >&2
  echo "Set ARM_PORT to the K1 controller device after checking lsusb/dmesg." >&2
  exit 3
fi

if ! timeout 20 ros2 topic echo "$POINT_TOPIC" --once >/dev/null 2>&1; then
  echo "ERROR: no live block point on $POINT_TOPIC" >&2
  exit 4
fi

if [[ "${1:-}" == "--check-only" ]]; then
  echo "K1 automatic arm prerequisites: OK"
  exit 0
fi

mkdir -p "$OUTPUT_DIR"
exec python3 tools/run_automatic_arm_yz2_multi_position.py \
  --enable-hardware \
  --acknowledge-j3-physical-range \
  --task-mode pick_place \
  --acknowledge-soft-block-pick-place \
  --max-trials "$MAX_TRIALS" \
  --point-topic "$POINT_TOPIC" \
  --output-dir "$OUTPUT_DIR" \
  --execution-waypoints 48 \
  --segment-duration-ms 500 \
  --command-interval-ms 250 \
  --roadside-j1-pulse 650 \
  --lift-waypoints 8 \
  --port "$ARM_PORT"
