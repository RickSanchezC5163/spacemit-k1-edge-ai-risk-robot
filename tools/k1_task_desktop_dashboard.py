#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
import mimetypes
import os
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Optional

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import Float32, String
except Exception:  # noqa: BLE001 - dashboard must still serve without ROS sourced.
    rclpy = None
    Node = object
    Float32 = String = Odometry = None
    ExternalShutdownException = Exception


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>K1 任务控制台</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #05070b;
      --panel: #0f1724;
      --panel2: #121d2e;
      --line: #29364d;
      --text: #f8fafc;
      --muted: #9aa8bd;
      --ok: #22c55e;
      --warn: #f59e0b;
      --bad: #ef4444;
      --blue: #38bdf8;
      --violet: #a78bfa;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      background: var(--bg);
      color: var(--text);
      font-family: "Microsoft YaHei", "Noto Sans CJK SC", "Segoe UI", Arial, sans-serif;
      letter-spacing: 0;
    }
    header {
      height: 72px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      padding: 0 28px;
      border-bottom: 1px solid var(--line);
      background: #080d15;
    }
    h1 { margin: 0; font-size: 28px; font-weight: 800; }
    .sub { color: var(--muted); font-size: 15px; margin-top: 4px; }
    main {
      display: grid;
      grid-template-columns: 1.1fr .9fr;
      gap: 16px;
      padding: 16px;
    }
    .grid { display: grid; gap: 16px; }
    .cards { display: grid; grid-template-columns: repeat(4, minmax(120px, 1fr)); gap: 12px; }
    .card, .panel {
      background: var(--panel);
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 16px;
    }
    .label { color: var(--muted); font-size: 14px; margin-bottom: 8px; }
    .value { font-size: 32px; line-height: 1.1; font-weight: 900; }
    .unit { font-size: 16px; color: var(--muted); margin-left: 4px; }
    .ok { color: var(--ok); }
    .warn { color: var(--warn); }
    .bad { color: var(--bad); }
    .blue { color: var(--blue); }
    .violet { color: var(--violet); }
    .tasks { display: grid; gap: 10px; }
    .mission-head {
      display: flex;
      align-items: flex-start;
      justify-content: space-between;
      gap: 16px;
      margin-bottom: 14px;
    }
    .mission-title { margin: 0; font-size: 22px; }
    .mission-detail { margin-top: 6px; color: var(--muted); font-size: 14px; }
    .progress-track {
      width: 100%; height: 12px; overflow: hidden;
      border: 1px solid var(--line); border-radius: 4px; background: #070c14;
    }
    .progress-bar { width: 0; height: 100%; background: var(--ok); transition: width .25s ease; }
    .progress-meta { display: flex; justify-content: space-between; margin-top: 7px; color: var(--muted); font-size: 13px; }
    .actions { display: flex; flex-wrap: wrap; gap: 10px; margin-top: 16px; }
    .field-config {
      display: grid; grid-template-columns: auto minmax(240px, 1fr); gap: 12px;
      align-items: end; margin-top: 16px; padding: 12px; border: 1px solid var(--line);
      background: #0b1320;
    }
    .field-config label { display: grid; gap: 6px; color: var(--muted); font-size: 13px; }
    .segmented { display: flex; gap: 0; }
    .segmented input { position: absolute; opacity: 0; pointer-events: none; }
    .segmented span {
      min-height: 40px; min-width: 86px; padding: 0 14px; display: inline-flex;
      align-items: center; justify-content: center; border: 1px solid var(--line);
      color: var(--muted); background: #111b2b; cursor: pointer; font-weight: 700;
    }
    .segmented label:first-child span { border-radius: 6px 0 0 6px; }
    .segmented label:last-child span { border-radius: 0 6px 6px 0; border-left: 0; }
    .segmented input:checked + span { color: var(--text); background: #075985; border-color: #38bdf8; }
    .serial-input {
      height: 40px; width: 100%; border: 1px solid var(--line); border-radius: 6px;
      padding: 0 10px; color: var(--text); background: #070c14; font: inherit;
    }
    button, .link-button {
      min-height: 44px; border: 1px solid var(--line); border-radius: 6px;
      padding: 0 16px; color: var(--text); background: #172235;
      font: inherit; font-weight: 700; cursor: pointer;
      display: inline-flex; align-items: center; justify-content: center; text-decoration: none;
    }
    button.primary { background: #075985; border-color: #0ea5e9; }
    button.start { background: #166534; border-color: #22c55e; }
    button.stop { background: #7f1d1d; border-color: #ef4444; }
    button:disabled { cursor: not-allowed; opacity: .4; }
    .action-message { min-height: 20px; margin-top: 10px; color: var(--muted); font-size: 13px; }
    .report-progress { margin-top:14px; padding:11px 13px; border:1px solid var(--line); background:#0b1320; }
    .report-progress strong { display:block; margin-bottom:4px; color:#dce9f5; }
    .report-progress span { color:var(--muted); font-size:13px; }
    .task {
      display: grid;
      grid-template-columns: 28px 1fr auto;
      gap: 12px;
      align-items: center;
      background: var(--panel2);
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 12px;
    }
    .dot {
      width: 18px; height: 18px; border-radius: 50%;
      background: #334155; border: 2px solid #64748b;
    }
    .dot.ok { background: var(--ok); border-color: #86efac; }
    .dot.warn { background: var(--warn); border-color: #fde68a; }
    .dot.bad { background: var(--bad); border-color: #fecaca; }
    .task h3 { margin: 0; font-size: 18px; }
    .task p { margin: 4px 0 0; color: var(--muted); font-size: 13px; }
    .pill {
      border: 1px solid var(--line);
      border-radius: 999px;
      padding: 6px 10px;
      color: var(--muted);
      background: #09111d;
      font-size: 13px;
      white-space: nowrap;
    }
    table { width: 100%; border-collapse: collapse; }
    td { padding: 10px 8px; border-bottom: 1px solid var(--line); font-size: 15px; }
    td:first-child { color: var(--muted); width: 42%; }
    .footer { color: var(--muted); font-size: 13px; padding: 0 16px 16px; }
    @media (max-width: 1100px) {
      main { grid-template-columns: 1fr; }
      .cards { grid-template-columns: repeat(2, minmax(120px, 1fr)); }
    }
  </style>
</head>
<body>
  <header>
    <div>
      <h1>K1 复杂受限空间任务控制台</h1>
      <div class="sub">2m x 2m 复赛复刻场景 | 建图、风险识别、探图预览、处置准备</div>
    </div>
    <div id="clock" class="pill">--</div>
  </header>
  <main>
    <section class="grid">
      <div class="panel">
        <div class="mission-head">
          <div>
            <h2 class="mission-title">地图勘探任务</h2>
            <div id="missionDetail" class="mission-detail">等待准备任务</div>
          </div>
          <div id="missionPhase" class="pill">开机待命</div>
        </div>
        <div class="progress-track"><div id="missionProgress" class="progress-bar"></div></div>
        <div class="progress-meta"><span id="missionStep">0 / 57 步</span><span id="missionElapsed">计时未开始</span><span id="missionPercent">0%</span></div>
        <div class="field-config">
          <div class="label">机械臂模式
            <span class="segmented">
              <label><input name="armMode" type="radio" value="hardware"><span>实机</span></label>
              <label><input name="armMode" type="radio" value="simulated"><span>仿真</span></label>
            </span>
          </div>
          <label>机械臂串口
            <input id="armPort" class="serial-input" value="/dev/ttyUSB1" autocomplete="off" spellcheck="false">
          </label>
        </div>
        <div class="actions">
          <button id="prepareButton" class="primary" type="button" onclick="missionAction('prepare')">最终演示预热</button>
          <button id="startButton" class="start" type="button" onclick="missionAction('start')" disabled>一键开始最终演示</button>
          <button id="stopButton" class="stop" type="button" onclick="missionAction('stop')">紧急停止</button>
          <a class="link-button" href="http://192.168.43.40:8769/" target="_blank" rel="noopener">打开地图</a>
          <a class="link-button" href="http://192.168.43.40:8765/yolo_monitor.html" target="_blank" rel="noopener">打开风险识别</a>
          <a class="link-button" href="/reports/latest/" target="_blank" rel="noopener">查看最新报告</a>
        </div>
        <div id="actionMessage" class="action-message"></div>
        <div class="report-progress"><strong id="reportPhase">本地报告：等待任务完成</strong><span id="reportDetail">任务结束后将关闭任务进程并在 K1 本机生成报告。</span></div>
      </div>
      <div class="cards">
        <div class="card"><div class="label">电源</div><div id="battery" class="value">--</div><div id="batterySub" class="label">等待 /battery_voltage</div></div>
        <div class="card"><div class="label">前向距离</div><div id="front" class="value">--</div><div id="guardState" class="label">安全守护未启动</div></div>
        <div class="card"><div class="label">YOLO 帧率</div><div id="fps" class="value">--</div><div id="riskCount" class="label">风险事件 --</div></div>
        <div class="card"><div class="label">位置</div><div id="odom" class="value">--</div><div id="yaw" class="label">odom 未启动</div></div>
      </div>
      <div class="panel">
        <div class="label">任务步骤</div>
        <div class="tasks" id="tasks"></div>
      </div>
    </section>
    <section class="grid">
      <div class="panel">
        <div class="label">当前风险</div>
        <table>
          <tbody>
            <tr><td>告警</td><td id="alarm">--</td></tr>
            <tr><td>类别</td><td id="riskClass">--</td></tr>
            <tr><td>深度/距离</td><td id="riskDist">--</td></tr>
            <tr><td>事件数</td><td id="events">--</td></tr>
            <tr><td>Run 目录</td><td id="runDir">--</td></tr>
          </tbody>
        </table>
      </div>
      <div class="panel">
        <div class="label">系统状态</div>
        <table>
          <tbody>
            <tr><td>底盘待命</td><td id="procBase">--</td></tr>
            <tr><td>D435</td><td id="procD435">--</td></tr>
            <tr><td>YOLO EP</td><td id="procYolo">--</td></tr>
            <tr><td>Nav2/SLAM</td><td id="procNav2">--</td></tr>
            <tr><td>RRT</td><td id="procRrt">--</td></tr>
            <tr><td>机械臂任务</td><td id="armConfig">--</td></tr>
            <tr><td>最后刷新</td><td id="updated">--</td></tr>
          </tbody>
        </table>
      </div>
    </section>
  </main>
  <div class="footer">本界面只显示任务状态，不直接下发底盘速度。运动仍通过 /cmd_vel_raw 或 /input_cmd_vel 进入安全守护。</div>
<script>
const taskNames = [
  ["base", "底盘/雷达建图", "SLAM、/scan、/odom 与安全守护"],
  ["d435", "D435 RGB-D", "风险识别输入"],
  ["yolo", "YOLOv8n 本地推理", "SpaceMIT EP / CPU fallback"],
  ["rrt", "RRT/Nav2 探图", "2m 场景目标预览或执行"],
  ["risk", "风险点落图", "结构化事件与地图风险点"],
  ["report", "报告/处置准备", "人工处置任务与语音播报"]
];
function text(id, value, cls) {
  const el = document.getElementById(id);
  el.textContent = value;
  if (cls !== undefined) el.className = cls;
}
function fmt(n, d=2) {
  const x = Number(n);
  return Number.isFinite(x) ? x.toFixed(d) : "--";
}
function procText(ok) { return ok ? "运行中" : "未启动"; }
function procClass(ok) { return ok ? "ok" : "warn"; }
const missionLabels = {
  boot_idle: "开机待命",
  preparing: "正在准备",
  prepared: "等待放车",
  initializing_map: "初始化地图",
  running: "勘探执行中",
  arm_handoff_wait: "等待机械臂近场识别",
  arm_handoff_complete: "机械臂完成，继续任务",
  reporting: "生成最终报告",
  complete: "任务完成",
  stopped: "已停止",
  failed: "任务异常"
};
let configHydrated = false;
let configDirty = false;
document.querySelectorAll('input[name="armMode"], #armPort').forEach(el => {
  el.addEventListener('change', () => { configDirty = true; });
  el.addEventListener('input', () => { configDirty = true; });
});
function renderMission(data) {
  const mission = data.mission || {};
  const phase = mission.phase || "boot_idle";
  const total = Number(mission.total_steps || 57);
  const reported = Number(mission.completed_steps || 0);
  const live = Number(data.controller?.capture?.step_count || 0);
  const completed = phase === "running" ? Math.max(reported, live) : reported;
  const percent = total > 0 ? Math.max(0, Math.min(100, completed / total * 100)) : 0;
  text("missionPhase", missionLabels[phase] || phase, `pill ${phase === "failed" ? "bad" : (["complete", "prepared", "arm_handoff_wait", "arm_handoff_complete"].includes(phase) ? "ok" : "")}`);
  text("missionDetail", mission.detail || "等待准备任务");
  text("missionStep", `${completed} / ${total} 步`);
  text("missionPercent", `${Math.round(percent)}%`);
  const elapsed = Number(mission.elapsed_s);
  text("missionElapsed", Number.isFinite(elapsed) ? `已用 ${elapsed.toFixed(1)}s / ${mission.deadline_s || 300}s` : "计时未开始");
  document.getElementById("missionProgress").style.width = `${percent}%`;
  const busy = ["preparing", "initializing_map", "running", "arm_handoff_wait", "arm_handoff_complete", "reporting"].includes(phase);
  document.getElementById("prepareButton").disabled = busy;
  document.getElementById("startButton").disabled = phase !== "prepared";
  document.getElementById("startButton").textContent = "一键开始最终演示";
  document.getElementById("stopButton").disabled = phase === "boot_idle" || phase === "stopped";
  const config = data.mission_config || {};
  if (!configHydrated || !configDirty) {
    const radio = document.querySelector(`input[name="armMode"][value="${config.arm_mode || "hardware"}"]`);
    if (radio) radio.checked = true;
    document.getElementById("armPort").value = config.arm_port || "/dev/ttyUSB1";
    configHydrated = true;
  }
  const configLocked = busy || phase === "prepared";
  document.querySelectorAll('input[name="armMode"], #armPort').forEach(el => { el.disabled = configLocked; });
  text("armConfig", `${config.arm_mode === "hardware" ? "实机" : "仿真"} | ${config.arm_port || "--"}`,
       config.arm_mode === "hardware" ? "ok" : "warn");
}
function renderReport(data) {
  const report = data.report_generation || {};
  const labels = {collecting:"冻结证据", stopping_services:"释放任务资源", local_llm:"本地 Qwen 推理", local_llm_reuse:"合并 Qwen 预分析", rendering:"生成地图与 PDF", complete:"报告完成", failed:"报告失败"};
  const phase = report.phase || "idle";
  const percent = Number(report.progress_percent || 0);
  text("reportPhase", `本地报告：${labels[phase] || "等待任务完成"}${phase === "idle" ? "" : ` · ${percent}%`}`);
  const tokens = report.input_tokens ? ` · Tokens ${report.input_tokens}/${report.output_tokens || "--"}` : "";
  text("reportDetail", `${report.detail || "任务结束后将关闭任务进程并在 K1 本机生成报告。"}${tokens}`);
}
async function missionAction(action) {
  const message = document.getElementById("actionMessage");
  const labels = {prepare: "正在启动底层工具...", start: "正在初始化地图并开始任务...", stop: "正在发送停止命令..."};
  message.textContent = labels[action] || "正在处理...";
  document.querySelectorAll("button").forEach(button => button.disabled = true);
  try {
    const mode = document.querySelector('input[name="armMode"]:checked')?.value || "hardware";
    const body = action === "prepare" ? JSON.stringify({arm_mode: mode, arm_port: document.getElementById("armPort").value.trim()}) : null;
    const response = await fetch(`/api/mission/${action}`, {
      method: "POST", cache: "no-store", body,
      headers: body ? {"Content-Type": "application/json"} : {}
    });
    const payload = await response.json();
    if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
    message.textContent = payload.message || "指令已受理";
    if (action === "prepare") configDirty = false;
    setTimeout(refresh, 250);
  } catch (err) {
    message.textContent = "操作失败：" + err.message;
    await refresh();
  }
}
function renderTasks(data) {
  const p = data.processes || {};
  const riskEvents = Number(data.risk?.event_count || 0);
  const statuses = {
    base: data.ros?.odom?.fresh || data.ros?.guard?.fresh,
    d435: !!p.d435,
    yolo: !!p.yolo || Number(data.risk?.infer_fps || 0) > 0,
    rrt: !!p.rrt,
    risk: riskEvents > 0 || !!data.ros?.risk_alarm?.fresh,
    report: riskEvents > 0
  };
  const box = document.getElementById("tasks");
  box.innerHTML = taskNames.map(([id, name, desc]) => {
    const ok = !!statuses[id];
    const dot = ok ? "ok" : "warn";
    const state = ok ? "就绪" : "等待";
    return `<div class="task"><div class="dot ${dot}"></div><div><h3>${name}</h3><p>${desc}</p></div><div class="pill">${state}</div></div>`;
  }).join("");
}
async function refresh() {
  try {
    const res = await fetch("/api/status?ts=" + Date.now(), {cache: "no-store"});
    const data = await res.json();
    const voltage = data.ros?.battery_voltage_v;
    const rawVoltage = data.ros?.battery_raw_voltage_v;
    const percent = data.ros?.battery_percent;
    if (Number.isFinite(Number(voltage))) {
      const low = !!data.ros?.battery_low;
      const warn = low || Number(percent) < 25;
      text("battery", fmt(voltage, 2) + "V", low ? "value bad" : (warn ? "value warn" : "value ok"));
      if (low) {
        text("batterySub", `低电压提醒: <= ${fmt(data.ros?.battery_warn_v, 2)}V`);
      } else if (Number.isFinite(Number(rawVoltage))) {
        text("batterySub", `估算 ${fmt(percent, 0)}% | raw ${fmt(rawVoltage, 2)}V + ${fmt(data.ros?.battery_offset_v, 2)}V`);
      } else {
        text("batterySub", Number.isFinite(Number(percent)) ? `估算 ${fmt(percent, 0)}%` : "3S 电池电压");
      }
    } else {
      text("battery", "--", "value warn");
      text("batterySub", "等待 /battery_voltage");
    }
    const front = data.ros?.guard?.front_min_range_m ?? data.ros?.guard?.front_p10_range_m;
    text("front", Number.isFinite(Number(front)) ? fmt(front, 2) + "m" : "--", "value blue");
    text("guardState", data.ros?.guard?.state || "安全守护未启动");
    if (data.risk?.infer_fps) text("fps", fmt(data.risk.infer_fps, 2), "value violet"); else text("fps", "--", "value warn");
    text("riskCount", "风险事件 " + (data.risk?.event_count ?? "--"));
    const od = data.ros?.odom || {};
    if (od.fresh) {
      text("odom", `${fmt(od.x, 1)},${fmt(od.y, 1)}`, "value");
      text("yaw", `yaw ${fmt(od.yaw_deg, 0)}°`);
    } else {
      text("odom", "--", "value warn");
      text("yaw", "odom 未启动");
    }
    const latest = data.risk?.latest_event || data.ros?.risk_alarm?.payload || {};
    text("alarm", (data.risk?.alarm_active || latest.alarm) ? "ALARM" : "未报警", (data.risk?.alarm_active || latest.alarm) ? "bad" : "ok");
    text("riskClass", latest.class_name || "--");
    text("riskDist", latest.distance_m ? fmt(latest.distance_m, 3) + "m" : "--");
    text("events", data.risk?.event_count ?? "--");
    text("runDir", data.run_dir || "--");
    const p = data.processes || {};
    text("procD435", procText(p.d435), procClass(p.d435));
    text("procBase", procText(p.base), procClass(p.base));
    text("procYolo", procText(p.yolo), procClass(p.yolo));
    text("procNav2", procText(p.nav2_or_mapping), procClass(p.nav2_or_mapping));
    text("procRrt", procText(p.rrt), procClass(p.rrt));
    text("updated", data.updated_at || "--");
    text("clock", data.local_time || "--");
    renderMission(data);
    renderReport(data);
    renderTasks(data);
  } catch (err) {
    text("updated", "连接失败: " + err.message, "bad");
  }
}
refresh();
setInterval(refresh, 1000);
</script>
</body>
</html>
"""


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def read_json(path: Path) -> Optional[Dict[str, Any]]:
    try:
        if not path.exists():
            return None
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def read_json_url(url: str, timeout: float = 0.35) -> Optional[Dict[str, Any]]:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            return json.load(response)
    except Exception:
        return None


def url_ready(url: str, timeout: float = 0.25) -> bool:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            return response.status == 200
    except Exception:
        return False


def proc_running(pattern: str) -> bool:
    try:
        result = subprocess.run(
            ["pgrep", "-f", pattern],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        return result.returncode == 0
    except Exception:
        return False


def estimate_3s_percent(voltage: Optional[float]) -> Optional[float]:
    if voltage is None:
        return None
    # Conservative display estimate for a 3S LiPo pack under light load.
    return max(0.0, min(100.0, (float(voltage) - 9.6) / (12.6 - 9.6) * 100.0))


def env_float(name: str, default: float) -> float:
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return default


class DashboardState:
    def __init__(self, repo_dir: Path):
        self.repo_dir = repo_dir
        self.mission_runtime_dir = repo_dir / "outputs" / "k1_semantic_boot_mission"
        self.mission_status_path = self.mission_runtime_dir / "status.json"
        self.mission_config_path = self.mission_runtime_dir / "ui_config.json"
        self.latest_report_dir = repo_dir / "outputs" / "k1_reports" / "latest"
        self.report_generation_status_path = repo_dir / "outputs" / "k1_reports" / "generation_status.json"
        self.lock = threading.Lock()
        self.battery_raw_voltage_v: Optional[float] = None
        self.battery_offset_v = env_float("K1_BATTERY_VOLTAGE_OFFSET_V", 0.83)
        self.battery_warn_v = env_float("K1_BATTERY_WARN_V", 3.7 * 3.0)
        self.battery_time = 0.0
        self.guard_payload: Optional[Dict[str, Any]] = None
        self.guard_time = 0.0
        self.odom_payload: Optional[Dict[str, Any]] = None
        self.odom_time = 0.0
        self.risk_alarm_payload: Optional[Dict[str, Any]] = None
        self.risk_alarm_time = 0.0

    def mission_config(self) -> Dict[str, str]:
        saved = read_json(self.mission_config_path) or {}
        mode = str(saved.get("arm_mode") or os.environ.get("K1_TASK_ARM_MODE") or "hardware")
        if mode not in {"hardware", "simulated"}:
            mode = "hardware"
        return {
            "arm_mode": mode,
            "arm_port": str(saved.get("arm_port") or os.environ.get("K1_ARM_PORT") or "/dev/ttyUSB1"),
        }

    def save_mission_config(self, options: Optional[Dict[str, Any]]) -> Dict[str, str]:
        options = options or {}
        mode = str(options.get("arm_mode") or self.mission_config()["arm_mode"])
        arm_port = str(options.get("arm_port") or self.mission_config()["arm_port"]).strip()
        if mode not in {"hardware", "simulated"}:
            raise ValueError("机械臂模式必须是 hardware 或 simulated")
        if not arm_port.startswith("/dev/") or ".." in arm_port:
            raise ValueError("机械臂串口必须是 /dev/ 下的设备路径")
        payload = {"arm_mode": mode, "arm_port": arm_port}
        self.mission_runtime_dir.mkdir(parents=True, exist_ok=True)
        temporary = self.mission_config_path.with_suffix(".tmp")
        temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temporary.replace(self.mission_config_path)
        return payload

    def mission_status(self) -> Dict[str, Any]:
        return read_json(self.mission_status_path) or {
            "schema_version": "k1_semantic_boot_mission_v1",
            "phase": "boot_idle",
            "detail": "等待准备任务",
            "completed_steps": 0,
            "total_steps": 57,
            "run_dir": None,
            "log_path": None,
        }

    def run_dir(self, mission: Optional[Dict[str, Any]] = None) -> Optional[Path]:
        mission_run_dir = (mission or {}).get("run_dir")
        if mission_run_dir:
            return Path(str(mission_run_dir))
        current_file = self.repo_dir / ".current_real_k1_rrt_nav2_run_dir"
        try:
            if current_file.exists():
                text = current_file.read_text(encoding="utf-8").strip()
                if text:
                    return Path(text)
        except Exception:
            pass
        return None

    def launch_mission_action(self, action: str, options: Optional[Dict[str, Any]] = None) -> int:
        if action not in {"prepare", "start", "stop"}:
            raise ValueError(f"unsupported mission action: {action}")
        phase = str(self.mission_status().get("phase") or "boot_idle")
        if action == "start" and phase != "prepared":
            raise RuntimeError(f"任务尚未准备完成，当前阶段：{phase}")
        if action == "prepare" and phase in {
            "preparing",
            "initializing_map",
            "running",
            "arm_handoff_wait",
            "arm_handoff_complete",
        }:
            raise RuntimeError("当前任务操作尚未结束")

        config = self.save_mission_config(options) if action == "prepare" else self.mission_config()

        self.mission_runtime_dir.mkdir(parents=True, exist_ok=True)
        log_path = self.mission_runtime_dir / "dashboard_actions.log"
        script = self.repo_dir / "tools" / "run_k1_semantic_boot_mission.sh"
        if not script.exists():
            raise RuntimeError(f"任务启动脚本不存在：{script}")
        with log_path.open("ab") as stream:
            child_env = os.environ.copy()
            child_env.update(
                {
                    "K1_BOOT_MISSION_ARM_MODE": config["arm_mode"],
                    "K1_ARM_PORT": config["arm_port"],
                    "K1_ARM_RESPONSE_TIMEOUT_S": "10",
                    "K1_ARM_NO_RESPONSE_POLICY": "continue",
                    "FASTDDS_BUILTIN_TRANSPORTS": "UDPv4",
                }
            )
            process = subprocess.Popen(
                ["bash", str(script), action],
                cwd=str(self.repo_dir),
                stdin=subprocess.DEVNULL,
                stdout=stream,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                env=child_env,
            )
        return int(process.pid)

    def snapshot(self) -> Dict[str, Any]:
        now = time.time()
        with self.lock:
            guard = dict(self.guard_payload or {})
            odom = dict(self.odom_payload or {})
            risk_alarm = dict(self.risk_alarm_payload or {})
            raw_voltage = self.battery_raw_voltage_v
            guard_fresh = now - self.guard_time <= 2.5
            odom_fresh = now - self.odom_time <= 2.5
            alarm_fresh = now - self.risk_alarm_time <= 5.0
        corrected_voltage = None
        if raw_voltage is not None:
            corrected_voltage = round(float(raw_voltage) + self.battery_offset_v, 3)
        if guard:
            guard["fresh"] = guard_fresh
        if odom:
            odom["fresh"] = odom_fresh

        mission = self.mission_status()
        report_generation = read_json(self.report_generation_status_path) or {"phase": "idle", "progress_percent": 0}
        controller = read_json_url("http://127.0.0.1:8769/api/state") or {}
        run_dir = self.run_dir(mission)
        risk = {}
        if run_dir is not None:
            risk = (
                read_json(run_dir / "yolo_risk" / "alarm_state.json")
                or read_json(run_dir / "alarm_state.json")
                or {}
            )

        return {
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "local_time": datetime.now().strftime("%H:%M:%S"),
            "run_dir": None if run_dir is None else str(run_dir),
            "mission": mission,
            "mission_config": self.mission_config(),
            "report_generation": report_generation,
            "controller": controller,
            "services": {
                "mapping_http": bool(controller),
                "yolo_http": url_ready("http://127.0.0.1:8765/yolo_monitor.html"),
                "report_http": (self.latest_report_dir / "index.html").is_file(),
            },
            "ros": {
                "battery_voltage_v": corrected_voltage,
                "battery_raw_voltage_v": raw_voltage,
                "battery_offset_v": round(self.battery_offset_v, 3),
                "battery_warn_v": round(self.battery_warn_v, 3),
                "battery_low": corrected_voltage is not None and corrected_voltage <= self.battery_warn_v,
                "battery_percent": estimate_3s_percent(corrected_voltage),
                "guard": guard,
                "odom": odom,
                "risk_alarm": {"fresh": alarm_fresh, "payload": risk_alarm},
            },
            "risk": risk,
            "processes": {
                "base": proc_running("wheeltec_tank_base_safe.py") or proc_running("tank_base_safe.launch.py"),
                "d435": proc_running("realsense2_camera.*rs_launch.py")
                or proc_running("run_prelim_remote_mapping_yolo_arm_demo.py.*--frame-source realsense"),
                "yolo": proc_running("run_prelim_remote_mapping_yolo_arm_demo.py"),
                "nav2_or_mapping": proc_running("n10p_tank_nav2_slam.launch.py")
                or proc_running("n10p_tank_mapping_safety_guard.launch.py")
                or proc_running("slam_toolbox.*async_slam_toolbox_node"),
                "rrt": proc_running("sim_rrt_frontier_explorer.py"),
            },
        }


class RosStatusNode(Node):
    def __init__(self, state: DashboardState):
        super().__init__("k1_task_dashboard_status")
        self.state = state
        self.create_subscription(Float32, "/battery_voltage", self.battery_cb, 10)
        self.create_subscription(String, "/safety/front_obstacle", self.guard_cb, 10)
        self.create_subscription(String, "/perception/risk_alarm", self.risk_alarm_cb, 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)

    def battery_cb(self, msg: Float32) -> None:
        with self.state.lock:
            self.state.battery_raw_voltage_v = round(float(msg.data), 3)
            self.state.battery_time = time.time()

    def guard_cb(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            payload = {"raw": msg.data}
        with self.state.lock:
            self.state.guard_payload = payload
            self.state.guard_time = time.time()

    def risk_alarm_cb(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            payload = {"raw": msg.data}
        with self.state.lock:
            self.state.risk_alarm_payload = payload
            self.state.risk_alarm_time = time.time()

    def odom_cb(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        twist = msg.twist.twist
        yaw = yaw_from_quat(
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )
        payload = {
            "x": round(float(pose.position.x), 3),
            "y": round(float(pose.position.y), 3),
            "yaw_deg": round(math.degrees(yaw), 1),
            "linear_x_mps": round(float(twist.linear.x), 3),
            "angular_z_radps": round(float(twist.angular.z), 3),
        }
        with self.state.lock:
            self.state.odom_payload = payload
            self.state.odom_time = time.time()


def run_ros_thread(state: DashboardState) -> None:
    if rclpy is None:
        return
    try:
        rclpy.init()
        node = RosStatusNode(state)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    except Exception:
        return


def make_handler(state: DashboardState):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:
            return

        def _send(self, status: int, body: bytes, content_type: str) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802
            if self.path.startswith("/api/status"):
                body = json.dumps(state.snapshot(), ensure_ascii=False).encode("utf-8")
                self._send(200, body, "application/json; charset=utf-8")
                return
            if self.path in ("/", "/index.html"):
                self._send(200, HTML.encode("utf-8"), "text/html; charset=utf-8")
                return
            parsed_path = urllib.parse.unquote(urllib.parse.urlparse(self.path).path)
            if parsed_path.rstrip("/") == "/reports/latest":
                parsed_path = "/reports/latest/index.html"
            if parsed_path.startswith("/reports/latest/"):
                relative = parsed_path.removeprefix("/reports/latest/")
                root = state.latest_report_dir.resolve()
                candidate = (root / relative).resolve()
                if candidate.is_relative_to(root) and candidate.is_file():
                    content_type = mimetypes.guess_type(candidate.name)[0] or "application/octet-stream"
                    if content_type.startswith("text/") or content_type in {"application/json", "application/javascript"}:
                        content_type += "; charset=utf-8"
                    self._send(200, candidate.read_bytes(), content_type)
                    return
                self._send(404, b"report file not found\n", "text/plain; charset=utf-8")
                return
            self._send(404, b"not found\n", "text/plain; charset=utf-8")

        def do_POST(self) -> None:  # noqa: N802
            prefix = "/api/mission/"
            if not self.path.startswith(prefix):
                self._send(404, b"not found\n", "text/plain; charset=utf-8")
                return
            action = self.path[len(prefix) :].split("?", 1)[0]
            try:
                options: Optional[Dict[str, Any]] = None
                if action == "prepare":
                    length = int(self.headers.get("Content-Length", "0") or 0)
                    if length > 4096:
                        raise ValueError("请求内容过大")
                    if length:
                        options = json.loads(self.rfile.read(length).decode("utf-8"))
                        if not isinstance(options, dict):
                            raise ValueError("任务配置必须是 JSON 对象")
                pid = state.launch_mission_action(action, options)
                payload = {
                    "ok": True,
                    "action": action,
                    "pid": pid,
                    "message": {
                        "prepare": "准备流程已启动，车辆保持零速",
                        "start": "地图初始化和勘探任务已启动",
                        "stop": "停止命令已发送",
                    }[action],
                }
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self._send(202, body, "application/json; charset=utf-8")
            except (KeyError, ValueError) as exc:
                body = json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False).encode("utf-8")
                self._send(404, body, "application/json; charset=utf-8")
            except Exception as exc:
                body = json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False).encode("utf-8")
                self._send(409, body, "application/json; charset=utf-8")

    return Handler


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo-dir", default=str(Path(__file__).resolve().parents[1]))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8780)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    state = DashboardState(Path(args.repo_dir))
    threading.Thread(target=run_ros_thread, args=(state,), daemon=True).start()
    httpd = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(f"k1_task_dashboard listening on http://{args.host}:{args.port}/", flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
