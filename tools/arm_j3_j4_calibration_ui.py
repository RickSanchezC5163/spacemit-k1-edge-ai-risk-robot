#!/usr/bin/env python3
"""Qt UI for capturing hand-positioned J3/J4 calibration points."""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from collections import deque
from pathlib import Path
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.arm_j3_j4_calibration import fit_j3_candidate, fit_j4_candidate
from src.arm_joint_calibration import DEFAULT_CONFIG, ArmJointCalibration


SCHEMA = "arm_j3_j4_live_points_v1"
DEFAULT_POINTS = REPO_ROOT / "outputs" / "arm_j3_j4_calibration_points.json"
DEFAULT_CANDIDATE = REPO_ROOT / "outputs" / "arm_j3_j4_candidate_fit.json"


def load_document(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {"schema_version": SCHEMA, "created_at_unix": time.time(), "points": []}
    document = json.loads(path.read_text(encoding="utf-8"))
    if document.get("schema_version") != SCHEMA:
        raise ValueError(f"unsupported point schema in {path}")
    return document


def save_json(path: Path, document: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def run_ui(args: argparse.Namespace) -> int:
    import rclpy
    from PyQt5.QtCore import QTimer, Qt
    from PyQt5.QtGui import QColor
    from PyQt5.QtWidgets import (
        QApplication,
        QCheckBox,
        QComboBox,
        QDoubleSpinBox,
        QFormLayout,
        QGridLayout,
        QGroupBox,
        QHBoxLayout,
        QHeaderView,
        QLabel,
        QLineEdit,
        QMainWindow,
        QMessageBox,
        QPushButton,
        QSpinBox,
        QTableWidget,
        QTableWidgetItem,
        QTextEdit,
        QVBoxLayout,
        QWidget,
    )
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    class FeedbackNode(Node):
        def __init__(self) -> None:
            super().__init__("arm_j3_j4_calibration_ui")
            self.samples: deque[tuple[float, dict[int, int]]] = deque(maxlen=200)
            self.reference: dict[str, float] = {}
            self.last_raw_at = 0.0
            self.last_reference_at = 0.0
            self.create_subscription(String, args.raw_topic, self.on_raw, 30)
            self.create_subscription(JointState, args.reference_topic, self.on_reference, 30)

        def on_raw(self, message: String) -> None:
            try:
                payload = json.loads(message.data)
                pulses = {int(key): int(value) for key, value in payload["positions"].items()}
            except (KeyError, TypeError, ValueError, json.JSONDecodeError):
                return
            if all(servo_id in pulses for servo_id in (1, 2, 3, 4, 5)):
                now = time.monotonic()
                self.samples.append((now, pulses))
                self.last_raw_at = now

        def on_reference(self, message: JointState) -> None:
            if len(message.name) != len(message.position):
                return
            self.reference = {
                name: float(position) for name, position in zip(message.name, message.position)
            }
            self.last_reference_at = time.monotonic()

    class CalibrationWindow(QMainWindow):
        def __init__(self, node: FeedbackNode) -> None:
            super().__init__()
            self.node = node
            self.document = load_document(args.output)
            self.calibration = ArmJointCalibration.from_file(args.calibration)
            self.setWindowTitle("J3 / J4 真实机械臂校准采集器")
            self.setMinimumSize(980, 680)
            self.resize(1100, 760)
            self.build_ui()
            self.refresh_table()
            self.timer = QTimer(self)
            self.timer.timeout.connect(self.tick)
            self.timer.start(40)

        def build_ui(self) -> None:
            root = QWidget()
            layout = QVBoxLayout(root)
            layout.setContentsMargins(16, 14, 16, 14)
            layout.setSpacing(10)

            title = QLabel("J3 / J4 真实状态采点")
            title.setStyleSheet("font-size: 20px; font-weight: 600;")
            layout.addWidget(title)

            warning = QLabel(
                "只读采集：本窗口不会发送运动或卸力命令。托住机械臂并完成外部卸力后，"
                "先摆实物，再用 RViz 滑块对齐，保持静止后采集。"
            )
            warning.setWordWrap(True)
            warning.setStyleSheet(
                "background:#3b2f12;color:#ffd978;border:1px solid #7a6228;"
                "padding:9px;border-radius:4px;"
            )
            layout.addWidget(warning)

            status_box = QGroupBox("实时状态")
            status_layout = QGridLayout(status_box)
            self.raw_status = QLabel("等待真实反馈")
            self.ref_status = QLabel("等待 RViz 参考角")
            status_layout.addWidget(QLabel("控制板"), 0, 0)
            status_layout.addWidget(self.raw_status, 0, 1)
            status_layout.addWidget(QLabel("RViz /joint_states"), 0, 2)
            status_layout.addWidget(self.ref_status, 0, 3)
            self.pulse_labels: dict[int, QLabel] = {}
            for index, servo_id in enumerate((1, 2, 3, 4, 5)):
                label = QLabel("--")
                label.setAlignment(Qt.AlignCenter)
                label.setMinimumWidth(86)
                label.setStyleSheet("font-family: monospace; font-size: 16px;")
                self.pulse_labels[servo_id] = label
                status_layout.addWidget(QLabel(f"ID{servo_id}"), 1, index * 2)
                status_layout.addWidget(label, 1, index * 2 + 1)
            self.j3_reference = QLabel("--")
            self.j4_reference = QLabel("--")
            self.stability = QLabel("--")
            status_layout.addWidget(QLabel("J3参考"), 2, 0)
            status_layout.addWidget(self.j3_reference, 2, 1)
            status_layout.addWidget(QLabel("J4参考"), 2, 2)
            status_layout.addWidget(self.j4_reference, 2, 3)
            status_layout.addWidget(QLabel("最近窗口稳定度"), 2, 4)
            status_layout.addWidget(self.stability, 2, 5, 1, 4)
            layout.addWidget(status_box)

            capture_box = QGroupBox("采集当前静止姿态")
            capture_layout = QHBoxLayout(capture_box)
            form = QFormLayout()
            self.joint_combo = QComboBox()
            self.joint_combo.addItems(["j4", "j3"])
            self.label_edit = QLineEdit()
            self.label_edit.setPlaceholderText("例如 j4_home / j3_120deg")
            self.home_check = QCheckBox("设为该关节唯一 home 锚点")
            self.sample_spin = QSpinBox()
            self.sample_spin.setRange(5, 100)
            self.sample_spin.setValue(20)
            self.spread_spin = QSpinBox()
            self.spread_spin.setRange(1, 30)
            self.spread_spin.setValue(6)
            self.manual_angle_check = QCheckBox("手动输入参考角")
            self.manual_angle = QDoubleSpinBox()
            self.manual_angle.setRange(-180.0, 180.0)
            self.manual_angle.setDecimals(3)
            self.manual_angle.setSuffix(" deg")
            self.manual_angle.setEnabled(False)
            self.manual_angle_check.toggled.connect(self.manual_angle.setEnabled)
            form.addRow("关节", self.joint_combo)
            form.addRow("标签", self.label_edit)
            form.addRow("", self.home_check)
            form.addRow("采样帧数", self.sample_spin)
            form.addRow("最大脉冲跨度", self.spread_spin)
            form.addRow("", self.manual_angle_check)
            form.addRow("参考角", self.manual_angle)
            capture_layout.addLayout(form, 1)

            button_column = QVBoxLayout()
            self.capture_button = QPushButton("采集当前点")
            self.capture_button.setMinimumHeight(52)
            self.capture_button.clicked.connect(self.capture_point)
            self.fit_button = QPushButton("生成候选拟合")
            self.fit_button.setMinimumHeight(42)
            self.fit_button.clicked.connect(self.fit_candidates)
            self.delete_button = QPushButton("删除选中点")
            self.delete_button.clicked.connect(self.delete_selected)
            button_column.addWidget(self.capture_button)
            button_column.addWidget(self.fit_button)
            button_column.addWidget(self.delete_button)
            button_column.addStretch(1)
            capture_layout.addLayout(button_column)
            layout.addWidget(capture_box)

            self.table = QTableWidget(0, 10)
            self.table.setHorizontalHeaderLabels(
                ["关节", "标签", "Home", "角度(deg)", "P2", "P3", "P4", "跨度", "帧数", "时间"]
            )
            self.table.setSelectionBehavior(QTableWidget.SelectRows)
            self.table.setSelectionMode(QTableWidget.SingleSelection)
            self.table.verticalHeader().setVisible(False)
            self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
            self.table.horizontalHeader().setStretchLastSection(True)
            layout.addWidget(self.table, 1)

            self.result_text = QTextEdit()
            self.result_text.setReadOnly(True)
            self.result_text.setMaximumHeight(120)
            self.result_text.setPlaceholderText("拟合结果与误差会显示在这里")
            layout.addWidget(self.result_text)

            path_label = QLabel(f"采点文件：{args.output}\n候选文件：{args.candidate_output}")
            path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            path_label.setStyleSheet("color:#8a8f98;")
            layout.addWidget(path_label)
            self.setCentralWidget(root)

        def tick(self) -> None:
            rclpy.spin_once(self.node, timeout_sec=0.0)
            now = time.monotonic()
            raw_ok = now - self.node.last_raw_at < 1.0
            ref_ok = now - self.node.last_reference_at < 1.0
            self.raw_status.setText("已连接" if raw_ok else "未连接")
            self.raw_status.setStyleSheet("color:#42c777;" if raw_ok else "color:#e05d5d;")
            self.ref_status.setText("已连接" if ref_ok else "未连接")
            self.ref_status.setStyleSheet("color:#42c777;" if ref_ok else "color:#e05d5d;")

            if self.node.samples:
                _, pulses = self.node.samples[-1]
                for servo_id, label in self.pulse_labels.items():
                    label.setText(str(pulses[servo_id]))
            self.j3_reference.setText(self.reference_text("j3"))
            self.j4_reference.setText(self.reference_text("j4"))
            self.update_stability()

        def reference_text(self, joint: str) -> str:
            if joint not in self.node.reference:
                return "--"
            return f"{math.degrees(self.node.reference[joint]):.3f} deg"

        def recent_samples(self) -> list[dict[int, int]]:
            count = self.sample_spin.value()
            if len(self.node.samples) < count:
                raise RuntimeError(f"有效反馈不足：{len(self.node.samples)}/{count} 帧")
            selected = list(self.node.samples)[-count:]
            if time.monotonic() - selected[-1][0] > 1.0:
                raise RuntimeError("真实反馈已经停止")
            return [pulses for _, pulses in selected]

        @staticmethod
        def summarize(samples: list[dict[int, int]]) -> tuple[dict[str, float], dict[str, int]]:
            medians: dict[str, float] = {}
            spreads: dict[str, int] = {}
            for servo_id in (1, 2, 3, 4, 5):
                values = [sample[servo_id] for sample in samples]
                medians[str(servo_id)] = float(statistics.median(values))
                spreads[str(servo_id)] = max(values) - min(values)
            return medians, spreads

        def update_stability(self) -> None:
            try:
                _, spreads = self.summarize(self.recent_samples())
            except RuntimeError as exc:
                self.stability.setText(str(exc))
                self.stability.setStyleSheet("color:#d4a64a;")
                return
            joint = self.joint_combo.currentText()
            ids = (2, 3) if joint == "j3" else (4,)
            maximum = max(spreads[str(servo_id)] for servo_id in ids)
            self.stability.setText(
                "  ".join(f"ID{servo_id}: {spreads[str(servo_id)]}" for servo_id in ids)
            )
            self.stability.setStyleSheet(
                "color:#42c777;" if maximum <= self.spread_spin.value() else "color:#e05d5d;"
            )

        def selected_angle(self, joint: str) -> tuple[float, str]:
            if self.manual_angle_check.isChecked():
                return self.manual_angle.value(), "ui_manual"
            if joint not in self.node.reference:
                raise RuntimeError(f"{joint} 未从 {args.reference_topic} 收到参考角")
            return math.degrees(self.node.reference[joint]), args.reference_topic

        def capture_point(self) -> None:
            try:
                joint = self.joint_combo.currentText()
                label = self.label_edit.text().strip()
                if not label:
                    raise ValueError("请填写唯一标签")
                if any(point["label"] == label for point in self.document["points"]):
                    raise ValueError(f"标签已存在：{label}")
                if self.home_check.isChecked() and any(
                    point.get("joint") == joint and point.get("is_home")
                    for point in self.document["points"]
                ):
                    raise ValueError(f"{joint} 已有 home 锚点，请先删除旧点")
                samples = self.recent_samples()
                pulses, spreads = self.summarize(samples)
                ids = (2, 3) if joint == "j3" else (4,)
                unstable = [
                    servo_id
                    for servo_id in ids
                    if spreads[str(servo_id)] > self.spread_spin.value()
                ]
                if unstable:
                    raise RuntimeError(f"脉冲仍在抖动，超限 ID：{unstable}")
                angle_deg, angle_source = self.selected_angle(joint)
                point = {
                    "label": label,
                    "joint": joint,
                    "is_home": self.home_check.isChecked(),
                    "urdf_angle_deg": angle_deg,
                    "urdf_angle_rad": math.radians(angle_deg),
                    "angle_source": angle_source,
                    "pulses": pulses,
                    "pulse_spread": spreads,
                    "sample_count": len(samples),
                    "captured_at_unix": time.time(),
                }
                self.document["points"].append(point)
                save_json(args.output, self.document)
                self.refresh_table()
                self.label_edit.clear()
                self.home_check.setChecked(False)
                self.result_text.setPlainText(
                    f"已采集 {joint}/{label}: {angle_deg:.3f} deg, pulses={pulses}"
                )
            except Exception as exc:
                QMessageBox.warning(self, "采集失败", str(exc))

        def refresh_table(self) -> None:
            points = self.document["points"]
            self.table.setRowCount(len(points))
            for row, point in enumerate(points):
                pulses = point["pulses"]
                joint = point["joint"]
                ids = (2, 3) if joint == "j3" else (4,)
                spread_text = ", ".join(
                    f"ID{servo_id}:{point['pulse_spread'][str(servo_id)]}" for servo_id in ids
                )
                values = [
                    joint,
                    point["label"],
                    "yes" if point.get("is_home") else "",
                    f"{point['urdf_angle_deg']:.3f}",
                    f"{pulses['2']:.1f}",
                    f"{pulses['3']:.1f}",
                    f"{pulses['4']:.1f}",
                    spread_text,
                    str(point["sample_count"]),
                    time.strftime("%H:%M:%S", time.localtime(point["captured_at_unix"])),
                ]
                for column, value in enumerate(values):
                    item = QTableWidgetItem(value)
                    if point.get("is_home"):
                        item.setBackground(QColor("#254a36"))
                    self.table.setItem(row, column, item)

        def delete_selected(self) -> None:
            row = self.table.currentRow()
            if row < 0:
                return
            point = self.document["points"][row]
            answer = QMessageBox.question(
                self,
                "删除采点",
                f"删除 {point['joint']}/{point['label']}？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer == QMessageBox.Yes:
                del self.document["points"][row]
                save_json(args.output, self.document)
                self.refresh_table()

        def fit_candidates(self) -> None:
            try:
                candidate: dict[str, Any] = {
                    "schema_version": "arm_j3_j4_candidate_fit_v1",
                    "source_points": str(args.output),
                    "generated_at_unix": time.time(),
                    "approved": False,
                }
                joints = {point["joint"] for point in self.document["points"]}
                if "j3" in joints:
                    candidate["j3"] = fit_j3_candidate(self.document, self.calibration)
                if "j4" in joints:
                    candidate["j4"] = fit_j4_candidate(self.document)
                if len(candidate) == 4:
                    raise ValueError("当前没有可拟合的采点")
                save_json(args.candidate_output, candidate)
                lines = []
                for joint in ("j3", "j4"):
                    if joint in candidate:
                        result = candidate[joint]
                        lines.append(
                            f"{joint}: slope={result['slope']:.8f}, "
                            f"RMSE={result['rmse_deg']:.2f}deg, "
                            f"max={result['max_error_deg']:.2f}deg, "
                            f"span={result['angle_span_deg']:.1f}deg"
                        )
                self.result_text.setPlainText("\n".join(lines))
            except Exception as exc:
                QMessageBox.warning(self, "拟合失败", str(exc))

        def closeEvent(self, event) -> None:
            self.timer.stop()
            event.accept()

    rclpy.init()
    node = FeedbackNode()
    app = QApplication(sys.argv[:1])
    window = CalibrationWindow(node)
    window.show()
    try:
        return app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-topic", default="/arm_bus/raw_feedback")
    parser.add_argument("--reference-topic", default="/joint_states")
    parser.add_argument("--output", type=Path, default=DEFAULT_POINTS)
    parser.add_argument("--candidate-output", type=Path, default=DEFAULT_CANDIDATE)
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CONFIG)
    return parser


def main() -> int:
    return run_ui(build_parser().parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
