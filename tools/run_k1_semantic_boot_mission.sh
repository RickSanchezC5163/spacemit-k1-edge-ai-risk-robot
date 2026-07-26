#!/usr/bin/env bash
set -euo pipefail

export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

REPO_DIR="${REPO_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
RUNTIME_DIR="${K1_BOOT_MISSION_RUNTIME_DIR:-${REPO_DIR}/outputs/k1_semantic_boot_mission}"
PACKAGE_DIR="${K1_BOOT_MISSION_PACKAGE_DIR:-${REPO_DIR}/docs/results/real_k1_semantic_route_light_validation_20260722/manual_voice_route_capture_20260722_233446/final_57_step_live_replay}"
CONTROLLER_HTML="${PACKAGE_DIR}/k1_semantic_mapping_controller.html"
ROUTE_JSON="${PACKAGE_DIR}/voice_route_57_steps.json"
REPLAY_EVENTS="${PACKAGE_DIR}/replay_events_57_steps.jsonl"
STATUS_FILE="${RUNTIME_DIR}/status.json"
LOCK_DIR="${RUNTIME_DIR}/operation.lock.d"
REPLAY_PID_FILE="${RUNTIME_DIR}/replay.pid"
ARM_HANDOFF_PID_FILE="${RUNTIME_DIR}/arm_handoff.pid"
BOOT_ID_FILE="${RUNTIME_DIR}/boot_id"
TIMING_FILE="${RUNTIME_DIR}/timing.json"
DEADLINE_S="${K1_BOOT_MISSION_DEADLINE_S:-300}"
REQUIRE_ARM="${K1_BOOT_MISSION_REQUIRE_ARM:-1}"
ARM_MODE="${K1_BOOT_MISSION_ARM_MODE:-simulated}"
SIMULATED_ARM_DURATION_S="${K1_SIMULATED_ARM_DURATION_S:-30}"
ARM_HANDOFF_TIMEOUT_S="${K1_ARM_HANDOFF_TIMEOUT_S:-90}"
ARM_RESPONSE_TIMEOUT_S="${K1_ARM_RESPONSE_TIMEOUT_S:-10}"
ARM_NO_RESPONSE_POLICY="${K1_ARM_NO_RESPONSE_POLICY:-continue}"
TOTAL_STEPS=57
DEFAULT_ARM_HANDOFF_STEP=27
ACTION="${1:-status}"

case "${ARM_MODE}" in
  hardware|simulated) ;;
  *)
    echo "invalid K1_BOOT_MISSION_ARM_MODE: ${ARM_MODE}" >&2
    exit 2
    ;;
esac
case "${ARM_NO_RESPONSE_POLICY}" in
  continue|fail) ;;
  *)
    echo "invalid K1_ARM_NO_RESPONSE_POLICY: ${ARM_NO_RESPONSE_POLICY}" >&2
    exit 2
    ;;
esac
if [[ "${ARM_MODE}" == "simulated" && -z "${K1_BOOT_MISSION_ARM_HANDOFF_COMMAND:-}" ]]; then
  K1_BOOT_MISSION_ARM_HANDOFF_COMMAND="python3 tools/run_k1_simulated_arm_handoff.py"
elif [[ "${ARM_MODE}" == "hardware" && -z "${K1_BOOT_MISSION_ARM_HANDOFF_COMMAND:-}" ]]; then
  K1_BOOT_MISSION_ARM_HANDOFF_COMMAND="source /opt/ros/humble/setup.bash && source '${REPO_DIR}/install/setup.bash' && python3 tools/run_k1_real_arm_handoff.py"
fi
export K1_BOOT_MISSION_ARM_MODE="${ARM_MODE}"
export K1_BOOT_MISSION_ARM_HANDOFF_COMMAND="${K1_BOOT_MISSION_ARM_HANDOFF_COMMAND:-}"
export K1_SIMULATED_ARM_DURATION_S="${SIMULATED_ARM_DURATION_S}"

mkdir -p "${RUNTIME_DIR}"
cd "${REPO_DIR}"

write_status() {
  local phase="$1"
  local detail="$2"
  local completed_steps="${3:-0}"
  local run_dir="${4:-}"
  local log_path="${5:-}"
  python3 - "${STATUS_FILE}" "${phase}" "${detail}" "${completed_steps}" \
    "${TOTAL_STEPS}" "${run_dir}" "${log_path}" "${TIMING_FILE}" "${DEADLINE_S}" <<'PY'
import json
import os
import sys
import tempfile
import time
from datetime import datetime

path, phase, detail, completed, total, run_dir, log_path, timing_path, deadline_s = sys.argv[1:]
payload = {
    "schema_version": "k1_semantic_boot_mission_v1",
    "phase": phase,
    "detail": detail,
    "completed_steps": int(completed),
    "total_steps": int(total),
    "run_dir": run_dir or None,
    "log_path": log_path or None,
    "updated_at": datetime.now().isoformat(timespec="seconds"),
    "mapping_url": "http://192.168.43.40:8769/",
    "yolo_url": "http://192.168.43.40:8765/yolo_monitor.html",
}
try:
    timing = json.load(open(timing_path, encoding="utf-8"))
    started_epoch = float(timing["started_epoch"])
    elapsed_s = max(0.0, time.time() - started_epoch)
    deadline = float(deadline_s)
    payload.update(
        {
            "started_at": timing["started_at"],
            "elapsed_s": round(elapsed_s, 1),
            "deadline_s": deadline,
            "remaining_s": round(deadline - elapsed_s, 1),
            "deadline_met": phase == "complete" and elapsed_s <= deadline,
        }
    )
except Exception:
    pass
directory = os.path.dirname(path)
fd, temporary = tempfile.mkstemp(prefix=".status-", suffix=".json", dir=directory)
try:
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    os.replace(temporary, path)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
PY
}

read_phase() {
  python3 - "${STATUS_FILE}" <<'PY'
import json
import sys
try:
    print(json.load(open(sys.argv[1], encoding="utf-8")).get("phase", "boot_idle"))
except Exception:
    print("boot_idle")
PY
}

stop_replay() {
  curl -fsS -X POST -H 'Content-Type: application/json' -d '{}' \
    http://127.0.0.1:8769/api/stop >/dev/null 2>&1 || true
  if [[ -s "${REPLAY_PID_FILE}" ]]; then
    local pid
    pid="$(tr -cd '0-9' < "${REPLAY_PID_FILE}")"
    [[ -z "${pid}" ]] || kill -INT "${pid}" 2>/dev/null || true
  fi
  pkill -INT -f 'replay_k1_semantic_voice_route.py.*--execute' 2>/dev/null || true
  sleep 1
  pkill -TERM -f 'replay_k1_semantic_voice_route.py.*--execute' 2>/dev/null || true
  rm -f "${REPLAY_PID_FILE}"
}

stop_arm_handoff() {
  if [[ -s "${ARM_HANDOFF_PID_FILE}" ]]; then
    local pid
    pid="$(tr -cd '0-9' < "${ARM_HANDOFF_PID_FILE}")"
    if [[ -n "${pid}" ]]; then
      kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
      sleep 1
      kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
    fi
  fi
  rm -f "${ARM_HANDOFF_PID_FILE}"
}

if [[ "${ACTION}" == "stop" ]]; then
  mapfile -t previous_status < <(python3 - "${STATUS_FILE}" <<'PY'
import json
import sys
try:
    payload = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception:
    payload = {}
print(int(payload.get("completed_steps", 0)))
print(payload.get("run_dir") or "")
print(payload.get("log_path") or "")
PY
)
  stop_replay
  stop_arm_handoff
  operation_pids="$(pgrep -f 'run_k1_semantic_boot_mission.sh (prepare|start)$' 2>/dev/null || true)"
  for pid in ${operation_pids}; do
    pkill -TERM -P "${pid}" 2>/dev/null || true
    kill -TERM "${pid}" 2>/dev/null || true
  done
  write_status "stopped" "任务已停止，底层工具保持待命" \
    "${previous_status[0]:-0}" "${previous_status[1]:-}" "${previous_status[2]:-}"
  echo "mission stopped"
  exit 0
fi

if [[ "${ACTION}" == "boot-reset" ]]; then
  current_boot_id="$(tr -d '\r\n' < /proc/sys/kernel/random/boot_id)"
  previous_boot_id="$(tr -d '\r\n' < "${BOOT_ID_FILE}" 2>/dev/null || true)"
  if [[ "${current_boot_id}" != "${previous_boot_id}" ]]; then
    write_status "boot_idle" "等待准备任务" 0
    printf '%s\n' "${current_boot_id}" > "${BOOT_ID_FILE}"
  fi
  echo "boot mission state initialized"
  exit 0
fi

if [[ "${ACTION}" == "status" ]]; then
  if [[ -s "${STATUS_FILE}" ]]; then
    cat "${STATUS_FILE}"
  else
    write_status "boot_idle" "等待准备任务" 0
    cat "${STATUS_FILE}"
  fi
  exit 0
fi

acquire_lock() {
  if mkdir "${LOCK_DIR}" 2>/dev/null; then
    printf '%s\n' "$$" > "${LOCK_DIR}/pid"
    return 0
  fi
  local owner=""
  owner="$(tr -cd '0-9' < "${LOCK_DIR}/pid" 2>/dev/null || true)"
  if [[ -n "${owner}" ]] && kill -0 "${owner}" 2>/dev/null; then
    return 1
  fi
  rm -f "${LOCK_DIR}/pid"
  rmdir "${LOCK_DIR}" 2>/dev/null || return 1
  mkdir "${LOCK_DIR}"
  printf '%s\n' "$$" > "${LOCK_DIR}/pid"
}

release_lock() {
  rm -f "${LOCK_DIR}/pid"
  rmdir "${LOCK_DIR}" 2>/dev/null || true
}

if ! acquire_lock; then
  echo "another mission operation is active" >&2
  exit 3
fi
trap release_lock EXIT

CURRENT_RUN_DIR=""
CURRENT_LOG_PATH=""
on_error() {
  local rc=$?
  trap - ERR
  stop_arm_handoff || true
  if [[ "$(read_phase)" != "failed" ]]; then
    write_status "failed" "任务初始化或执行失败，请检查任务日志" 0 \
      "${CURRENT_RUN_DIR}" "${CURRENT_LOG_PATH}" || true
  fi
  exit "${rc}"
}
trap on_error ERR

case "${ACTION}" in
  prepare)
    rm -f "${TIMING_FILE}"
    if [[ "${REQUIRE_ARM}" == "1" ]]; then
      READINESS_FILE="${RUNTIME_DIR}/final_demo_readiness.json"
      trap - ERR
      set +e
      python3 tools/check_k1_final_demo_readiness.py \
        --repo-dir "${REPO_DIR}" --output "${READINESS_FILE}" \
        --arm-mode "${ARM_MODE}" >/dev/null
      readiness_rc=$?
      set -e
      trap on_error ERR
      if [[ "${readiness_rc}" -ne 0 ]]; then
        readiness_detail="$(python3 - "${READINESS_FILE}" <<'PY'
import json
import sys
errors = json.load(open(sys.argv[1], encoding="utf-8")).get("errors", [])
print("；".join(errors[:3]))
PY
)"
        write_status "failed" "最终演示就绪门未通过：${readiness_detail}" 0
        exit 11
      fi
    fi
    for required in "${CONTROLLER_HTML}" "${ROUTE_JSON}" "${REPLAY_EVENTS}"; do
      if [[ ! -f "${required}" ]]; then
        echo "required mission file is missing: ${required}" >&2
        exit 8
      fi
    done
    if [[ ! -c /dev/k1_syn6288 ]]; then
      echo "SYN6288 serial device is missing: /dev/k1_syn6288" >&2
      exit 4
    fi
    write_status "preparing" "正在启动底盘、雷达、控制器和 YOLO" 0
    stop_replay
    K1_SEMANTIC_EXCLUSIVE_BASE=1 \
      bash tools/start_k1_semantic_mapping_controller.sh mapping-stop >/dev/null 2>&1 || true

    K1_SEMANTIC_EXCLUSIVE_BASE=1 \
      K1_SEMANTIC_CONTROLLER_HTML="${CONTROLLER_HTML}" \
      K1_SEMANTIC_STOP_SETTLE_S="${K1_BOOT_MISSION_STOP_SETTLE_S:-0.35}" \
      K1_SEMANTIC_SETTLE_SAMPLES="${K1_BOOT_MISSION_SETTLE_SAMPLES:-5}" \
      bash tools/start_k1_semantic_mapping_controller.sh mapping-restart

    RUN_DIR="${REPO_DIR}/outputs/semantic_boot_mission_$(date +%Y%m%d_%H%M%S)"
    CURRENT_RUN_DIR="${RUN_DIR}"
    K1_YOLO_FRAME_SOURCE=realsense \
      K1_YOLO_INFERENCE_PERIOD_S=0.10 \
      bash tools/restart_integrated_yolo_risk_15fps_k1.sh "${RUN_DIR}"

    python3 - "${RUN_DIR}" <<'PY'
import json
import math
import os
import sys
import time
import urllib.request

run_dir = sys.argv[1]
deadline = time.monotonic() + 90.0
last_error = "services not ready"
while time.monotonic() < deadline:
    try:
        with urllib.request.urlopen("http://127.0.0.1:8769/api/state", timeout=2) as response:
            controller = json.load(response)
        with urllib.request.urlopen("http://127.0.0.1:8765/yolo_monitor.html", timeout=2) as response:
            yolo_http_ok = response.status == 200
        risk_path = os.path.join(run_dir, "yolo_risk", "alarm_state.json")
        risk = json.load(open(risk_path, encoding="utf-8"))
        odom = controller.get("odom") or {}
        pose = controller.get("map_pose") or {}
        scan = controller.get("scan") or {}
        if (
            controller.get("motion", {}).get("state") == "idle"
            and float(odom.get("age_s", 999)) <= 0.5
            and float(pose.get("age_s", math.inf)) <= 0.8
            and float(scan.get("age_s", math.inf)) <= 0.5
            and yolo_http_ok
            and float(risk.get("infer_fps") or 0) > 0
        ):
            raise SystemExit(0)
        last_error = "controller, odom, or YOLO is not ready"
    except Exception as exc:
        last_error = str(exc)
    time.sleep(1)
raise SystemExit(last_error)
PY

    if ! grep -q 'security_ply=0, security_start=False' \
      "${REPO_DIR}/outputs/semantic_mapping_controller_current/base.log"; then
      write_status "failed" "底盘安全帧参数不符合任务配置" 0 "${RUN_DIR}"
      exit 5
    fi

    write_status "prepared" "底层工具就绪，请将车辆放在初始位置" 0 "${RUN_DIR}"
    echo "mission prepared: ${RUN_DIR}"
    ;;

  start)
    phase="$(read_phase)"
    if [[ -n "${K1_BOOT_MISSION_START_STEP:-}" ]]; then
      START_STEP="${K1_BOOT_MISSION_START_STEP}"
    elif [[ "${phase}" == "arm_handoff_complete" ]]; then
      START_STEP="$(python3 - "${STATUS_FILE}" <<'PY'
import json
import sys
print(int(json.load(open(sys.argv[1], encoding="utf-8")).get("completed_steps", 0)) + 1)
PY
)"
    else
      START_STEP=1
    fi
    if [[ -n "${K1_BOOT_MISSION_END_STEP:-}" ]]; then
      END_STEP="${K1_BOOT_MISSION_END_STEP}"
    elif [[ "${phase}" == "arm_handoff_complete" ]]; then
      END_STEP="${TOTAL_STEPS}"
    else
      END_STEP="${DEFAULT_ARM_HANDOFF_STEP}"
    fi
    if [[ "${START_STEP}" -eq 1 ]]; then
      if [[ "${phase}" != "prepared" ]]; then
        echo "mission must be prepared before start; current phase=${phase}" >&2
        exit 6
      fi
    elif [[ "${START_STEP}" -lt 2 || "${START_STEP}" -gt "${TOTAL_STEPS}" ]]; then
      echo "invalid resume step: ${START_STEP}" >&2
      exit 6
    elif [[ "${phase}" != "failed" && "${phase}" != "stopped" && "${phase}" != "arm_handoff_complete" ]]; then
      echo "mission can resume only after failure, stop, or a verified arm handoff; current phase=${phase}" >&2
      exit 6
    fi
    if [[ "${END_STEP}" -lt "${START_STEP}" || "${END_STEP}" -gt "${TOTAL_STEPS}" ]]; then
      echo "invalid end step: ${END_STEP}; expected ${START_STEP}..${TOTAL_STEPS}" >&2
      exit 6
    fi
    if [[ "${START_STEP}" -eq 1 ]]; then
      python3 - "${TIMING_FILE}" <<'PY'
import json
import os
import sys
import time
from datetime import datetime

path = sys.argv[1]
temporary = path + ".tmp"
payload = {
    "started_epoch": time.time(),
    "started_at": datetime.now().astimezone().isoformat(timespec="seconds"),
}
with open(temporary, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
os.replace(temporary, path)
PY
    fi
    RUN_DIR="$(python3 - "${STATUS_FILE}" <<'PY'
import json
import sys
print(json.load(open(sys.argv[1], encoding="utf-8")).get("run_dir") or "")
PY
)"
    if [[ -z "${RUN_DIR}" ]]; then
      echo "prepared run directory is missing" >&2
      exit 7
    fi
    CURRENT_RUN_DIR="${RUN_DIR}"

    if [[ "${START_STEP}" -eq 1 ]]; then
      write_status "initializing_map" "复用已就绪地图并锁定初始位置" 0 "${RUN_DIR}"
    else
      write_status "initializing_map" "保留当前地图，从第 ${START_STEP} 步继续" \
        "$((START_STEP - 1))" "${RUN_DIR}"
    fi

    python3 <<'PY'
import json
import math
import time
import urllib.request

deadline = time.monotonic() + 90.0
last = "mapping preflight not ready"
while time.monotonic() < deadline:
    try:
        with urllib.request.urlopen("http://127.0.0.1:8769/api/state", timeout=2) as response:
            state = json.load(response)
        odom = state.get("odom") or {}
        pose = state.get("map_pose") or {}
        scan = state.get("scan") or {}
        if (
            state.get("motion", {}).get("state") == "idle"
            and float(odom.get("age_s", math.inf)) <= 0.5
            and float(pose.get("age_s", math.inf)) <= 0.8
            and float(scan.get("age_s", math.inf)) <= 0.5
        ):
            raise SystemExit(0)
        last = "odom, map pose, or scan is stale"
    except Exception as exc:
        last = str(exc)
    time.sleep(1)
raise SystemExit(last)
PY

    if [[ "${START_STEP}" -eq 1 ]]; then
      curl -fsS -X POST -H 'Content-Type: application/json' -d '{}' \
        http://127.0.0.1:8769/api/trail/reset >/dev/null
    fi

    timestamp="$(date +%Y%m%d_%H%M%S)"
    REPLAY_LOG="${RUN_DIR}/semantic_replay_${timestamp}.log"
    REPLAY_EVENT_LOG="${RUN_DIR}/semantic_replay_${timestamp}.jsonl"
    RISK_STATE="${RUN_DIR}/yolo_risk/alarm_state.json"
    CURRENT_LOG_PATH="${REPLAY_LOG}"
    write_status "running" "地图勘探执行中：$((START_STEP - 1))/${TOTAL_STEPS}" \
      "$((START_STEP - 1))" "${RUN_DIR}" "${REPLAY_LOG}"

    python3 tools/replay_k1_semantic_voice_route.py \
      "${REPLAY_EVENTS}" \
      "${ROUTE_JSON}" \
      --base-url http://127.0.0.1:8769 \
      --risk-state-json "${RISK_STATE}" \
      --syn-port /dev/k1_syn6288 \
      --step-pause-s 0.05 \
      --risk-sample-s "${K1_BOOT_MISSION_RISK_SAMPLE_S:-1.2}" \
      --pre-voice-settle-s "${K1_BOOT_MISSION_PRE_VOICE_SETTLE_S:-0.6}" \
      --speech-volume 16 \
      --speech-profile "${K1_BOOT_MISSION_SPEECH_PROFILE:-concise}" \
      --light-enable \
      --light-brightness "${K1_BOOT_MISSION_LIGHT_BRIGHTNESS:-100}" \
      --light-on-after-step 43 \
      --light-off-after-step 46 \
      --report-preanalysis-enable \
      --report-preanalysis-after-step 46 \
      --start-step "${START_STEP}" \
      --end-step "${END_STEP}" \
      --event-log "${REPLAY_EVENT_LOG}" \
      --execute >"${REPLAY_LOG}" 2>&1 &
    replay_pid=$!
    printf '%s\n' "${replay_pid}" > "${REPLAY_PID_FILE}"

    while kill -0 "${replay_pid}" 2>/dev/null; do
      completed="$(python3 <<'PY'
import json
import urllib.request
try:
    with urllib.request.urlopen("http://127.0.0.1:8769/api/state", timeout=1) as response:
        print(int(json.load(response).get("capture", {}).get("step_count", 0)))
except Exception:
    print(0)
PY
)"
      write_status "running" "地图勘探执行中：${completed}/${TOTAL_STEPS}" \
        "${completed}" "${RUN_DIR}" "${REPLAY_LOG}"
      sleep 1
    done

    trap - ERR
    set +e
    wait "${replay_pid}"
    replay_rc=$?
    set -e
    trap on_error ERR
    rm -f "${REPLAY_PID_FILE}"
    completed="$(python3 <<'PY'
import json
import urllib.request
try:
    with urllib.request.urlopen("http://127.0.0.1:8769/api/state", timeout=2) as response:
        print(int(json.load(response).get("capture", {}).get("step_count", 0)))
except Exception:
    print(0)
PY
)"
    if [[ "${replay_rc}" -eq 0 && "${completed}" -eq "${DEFAULT_ARM_HANDOFF_STEP}" && \
      "${END_STEP}" -eq "${DEFAULT_ARM_HANDOFF_STEP}" ]]; then
      curl -fsS -X POST -H 'Content-Type: application/json' -d '{}' \
        http://127.0.0.1:8769/api/stop >/dev/null 2>&1 || true
      ARM_HANDOFF_DIR="${RUN_DIR}/arm_clearance"
      ARM_HANDOFF_REQUEST="${ARM_HANDOFF_DIR}/request.json"
      ARM_HANDOFF_RESULT="${ARM_HANDOFF_DIR}/result.json"
      ARM_HANDOFF_PROGRESS="${ARM_HANDOFF_DIR}/progress.json"
      mkdir -p "${ARM_HANDOFF_DIR}"
      rm -f "${ARM_HANDOFF_RESULT}" "${ARM_HANDOFF_PROGRESS}"
      python3 - "${ARM_HANDOFF_REQUEST}" "${ARM_HANDOFF_RESULT}" "${completed}" \
        "${ARM_MODE}" "${ARM_RESPONSE_TIMEOUT_S}" "${ARM_NO_RESPONSE_POLICY}" <<'PY'
import json
import sys
from datetime import datetime

request_path, result_path, completed, arm_mode, response_timeout_s, no_response_policy = sys.argv[1:]
payload = {
    "schema_version": "k1_arm_handoff_request_v1",
    "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    "completed_steps": int(completed),
    "arm_mode": arm_mode,
    "base_must_remain_zero": True,
    "near_camera_mount": "ARM_TIP",
    "near_camera_localization_pose": "CALIBRATED_OBSERVATION_ONLY",
    "point_topic": "/detected_block/point",
    "reuse_integrated_d435_yolo": True,
    "second_camera_pipeline_allowed": False,
    "arm_serial_exclusive": True,
    "response_timeout_s": float(response_timeout_s),
    "no_response_policy": no_response_policy,
    "required_result_path": result_path,
    "resume_policy": (
        "ONLY_AFTER_EXPLICIT_SIMULATION_SUCCESS"
        if arm_mode == "simulated"
        else "ONLY_AFTER_HARDWARE_SUCCESS"
    ),
}
with open(request_path, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
PY
      if [[ "${ARM_MODE}" == "simulated" ]]; then
        arm_wait_detail="自主建图任务已暂停，底盘保持停止，正在模拟机械臂除障 ${SIMULATED_ARM_DURATION_S} 秒"
      else
        arm_wait_detail="自主建图任务已暂停，底盘保持停止，其他进程保持，等待机械臂近场识别与执行"
      fi
      write_status "arm_handoff_wait" "${arm_wait_detail}" \
        "${completed}" "${RUN_DIR}" "${REPLAY_LOG}"
      arm_handoff_pid=""
      if [[ -n "${K1_BOOT_MISSION_ARM_HANDOFF_COMMAND:-}" ]]; then
        K1_ARM_HANDOFF_RUN_DIR="${ARM_HANDOFF_DIR}" \
          K1_ARM_HANDOFF_REQUEST="${ARM_HANDOFF_REQUEST}" \
          K1_ARM_HANDOFF_RESULT="${ARM_HANDOFF_RESULT}" \
          K1_ARM_HANDOFF_PROGRESS="${ARM_HANDOFF_PROGRESS}" \
          K1_ARM_RISK_STATE="${RUN_DIR}/yolo_risk/alarm_state.json" \
          K1_SIMULATED_ARM_DURATION_S="${SIMULATED_ARM_DURATION_S}" \
          setsid bash -lc "${K1_BOOT_MISSION_ARM_HANDOFF_COMMAND}" \
          >"${ARM_HANDOFF_DIR}/handoff.log" 2>&1 &
        arm_handoff_pid=$!
        printf '%s\n' "${arm_handoff_pid}" > "${ARM_HANDOFF_PID_FILE}"
      fi
      arm_handoff_started_epoch="$(date +%s)"
      arm_response_received=0
      while true; do
        if [[ -s "${ARM_HANDOFF_PROGRESS}" ]]; then
          arm_response_received=1
        fi
        if [[ -s "${ARM_HANDOFF_RESULT}" ]]; then
          trap - ERR
          set +e
          python3 tools/check_k1_arm_handoff_result.py \
            --mode "${ARM_MODE}" "${ARM_HANDOFF_RESULT}"
          arm_result_rc=$?
          set -e
          trap on_error ERR
          if [[ "${arm_result_rc}" -eq 0 ]]; then
            rm -f "${ARM_HANDOFF_PID_FILE}"
            break
          fi
          write_status "failed" "机械臂近场处置未成功，底盘保持停止，不继续自主任务" \
            "${completed}" "${RUN_DIR}" "${ARM_HANDOFF_RESULT}"
          exit 9
        fi
        if [[ -n "${arm_handoff_pid}" ]] && ! kill -0 "${arm_handoff_pid}" 2>/dev/null; then
          trap - ERR
          set +e
          wait "${arm_handoff_pid}"
          arm_command_rc=$?
          set -e
          trap on_error ERR
          write_status "failed" \
            "机械臂交接命令提前退出，未生成有效结果（rc=${arm_command_rc}）" \
            "${completed}" "${RUN_DIR}" "${ARM_HANDOFF_DIR}/handoff.log"
          exit 9
        fi
        if [[ "${arm_response_received}" -eq 0 ]] && \
          (( $(date +%s) - arm_handoff_started_epoch >= ARM_RESPONSE_TIMEOUT_S )); then
          stop_arm_handoff
          if [[ "${ARM_NO_RESPONSE_POLICY}" == "continue" ]]; then
            python3 - "${ARM_HANDOFF_RESULT}" "${ARM_RESPONSE_TIMEOUT_S}" <<'PY'
import json
import os
import sys
from datetime import datetime

path, timeout_s = sys.argv[1:]
payload = {
    "schema_version": "k1_arm_handoff_result_v2",
    "status": "skipped_no_response",
    "hardware_executed": False,
    "automatic_home_attempted": False,
    "obstacle_removed": False,
    "returned_home": False,
    "base_zero_maintained": True,
    "post_verification": {"accepted": False, "basis": "arm_process_no_response"},
    "response_timeout_s": float(timeout_s),
    "completed_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    "resume_policy": "continue_from_step_28_without_arm_success_claim",
}
temporary = path + ".tmp"
with open(temporary, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
os.replace(temporary, path)
PY
            write_status "arm_handoff_complete" \
              "机械臂 10 秒内无响应，进程已终止；记录跳过状态并从第 28 步继续" \
              "${completed}" "${RUN_DIR}" "${ARM_HANDOFF_RESULT}"
            trap - EXIT
            release_lock
            exec env K1_BOOT_MISSION_START_STEP="$((completed + 1))" \
              K1_BOOT_MISSION_END_STEP="${TOTAL_STEPS}" bash "$0" start
          fi
          write_status "failed" \
            "机械臂 ${ARM_RESPONSE_TIMEOUT_S} 秒内无响应，已终止且底盘保持停止" \
            "${completed}" "${RUN_DIR}" "${ARM_HANDOFF_DIR}/handoff.log"
          exit 9
        fi
        if (( $(date +%s) - arm_handoff_started_epoch >= ARM_HANDOFF_TIMEOUT_S )); then
          stop_arm_handoff
          write_status "failed" \
            "机械臂交接超过 ${ARM_HANDOFF_TIMEOUT_S} 秒，已终止且底盘保持停止" \
            "${completed}" "${RUN_DIR}" "${ARM_HANDOFF_DIR}/handoff.log"
          exit 9
        fi
        sleep 1
      done
      if [[ "${ARM_MODE}" == "simulated" ]]; then
        arm_complete_detail="机械臂除障模拟完成，正在自动继续自主任务"
      else
        arm_complete_detail="机械臂处置完成，正在自动继续自主任务"
      fi
      write_status "arm_handoff_complete" "${arm_complete_detail}" \
        "${completed}" "${RUN_DIR}" "${ARM_HANDOFF_RESULT}"
      trap - EXIT
      release_lock
      exec env K1_BOOT_MISSION_START_STEP="$((completed + 1))" \
        K1_BOOT_MISSION_END_STEP="${TOTAL_STEPS}" bash "$0" start
    elif [[ "${replay_rc}" -eq 0 && "${completed}" -eq "${TOTAL_STEPS}" ]]; then
      if [[ "${REQUIRE_ARM}" == "1" ]]; then
        ARM_HANDOFF_RESULT="${RUN_DIR}/arm_clearance/result.json"
        if ! python3 tools/check_k1_arm_handoff_result.py \
          --mode "${ARM_MODE}" "${ARM_HANDOFF_RESULT}" >/dev/null 2>&1; then
          arm_skip_allowed="$(python3 - "${ARM_HANDOFF_RESULT}" "${ARM_NO_RESPONSE_POLICY}" <<'PY'
import json
import sys
try:
    result = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception:
    result = {}
print("1" if result.get("status") == "skipped_no_response" and sys.argv[2] == "continue" else "0")
PY
)"
          if [[ "${arm_skip_allowed}" == "1" ]]; then
            :
          else
          if [[ "${ARM_MODE}" == "simulated" ]]; then
            arm_evidence_detail="地图任务完成，但缺少有效的机械臂模拟结果"
          else
            arm_evidence_detail="地图任务完成，但缺少机械臂实机成功证据"
          fi
          write_status "failed" "${arm_evidence_detail}" \
            "${completed}" "${RUN_DIR}" "${REPLAY_LOG}"
          exit 12
          fi
        fi
      fi
      REPORT_LOG="${RUN_DIR}/local_report_generation.log"
      write_status "reporting" "57 步完成，正在合并本地 Qwen 结果并生成最终报告" \
        "${completed}" "${RUN_DIR}" "${REPORT_LOG}"
      trap - ERR
      set +e
      python3 tools/generate_k1_local_report_bundle.py --run-dir "${RUN_DIR}" \
        >"${REPORT_LOG}" 2>&1
      report_rc=$?
      set -e
      trap on_error ERR
      if [[ "${report_rc}" -ne 0 ]]; then
        write_status "failed" "最终报告生成失败" "${completed}" "${RUN_DIR}" "${REPORT_LOG}"
        exit "${report_rc}"
      fi
      if python3 - "${TIMING_FILE}" "${DEADLINE_S}" <<'PY'
import json
import sys
import time

timing = json.load(open(sys.argv[1], encoding="utf-8"))
raise SystemExit(0 if time.time() - float(timing["started_epoch"]) <= float(sys.argv[2]) else 1)
PY
      then
        arm_final_status="$(python3 - "${RUN_DIR}/arm_clearance/result.json" <<'PY'
import json
import sys
try:
    print(json.load(open(sys.argv[1], encoding="utf-8")).get("status", "missing"))
except Exception:
    print("missing")
PY
)"
        if [[ "${arm_final_status}" == "skipped_no_response" ]]; then
          complete_detail="自主巡检和最终报告已完成；机械臂无响应已安全终止并记录跳过"
        elif [[ "${ARM_MODE}" == "simulated" ]]; then
          complete_detail="自主巡检、机械臂除障模拟与最终报告全部完成"
        else
          complete_detail="自主巡检、机械臂交接与最终报告全部完成"
        fi
        write_status "complete" "${complete_detail}" \
          "${completed}" "${RUN_DIR}" "${REPORT_LOG}"
      else
        write_status "failed" "全链路已完成，但超过 300 秒复赛时限" \
          "${completed}" "${RUN_DIR}" "${REPORT_LOG}"
        exit 10
      fi
    else
      curl -fsS -X POST -H 'Content-Type: application/json' -d '{}' \
        http://127.0.0.1:8769/api/stop >/dev/null 2>&1 || true
      write_status "failed" "任务中止，请检查执行日志" "${completed}" "${RUN_DIR}" "${REPLAY_LOG}"
      exit "${replay_rc}"
    fi
    ;;

  *)
    echo "usage: $0 {boot-reset|prepare|start|stop|status}" >&2
    exit 2
    ;;
esac
