#!/usr/bin/env python3
"""Publish real xArm-controller pulse feedback as ROS 2 JointState messages."""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.arm_bus_servo_feedback import (
    HidRawPort,
    build_unload_packet,
    find_hiwonder_hidraw,
    read_positions,
)
from src.arm_joint_calibration import DEFAULT_CONFIG, ArmJointCalibration


JOINT_NAMES = ("j1", "j2", "j3", "j4")
DEFAULT_IDS = (1, 2, 3, 4, 5)
UNLOAD_CONFIRMATION = "I_AM_SUPPORTING_THE_ARM"


def parse_ids(value: str) -> tuple[int, ...]:
    try:
        return tuple(int(item.strip()) for item in value.split(",") if item.strip())
    except ValueError as exc:
        raise argparse.ArgumentTypeError("IDs must be comma-separated integers") from exc


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Read the 0x55/0x15 bus-servo controller feedback and publish "
            "sensor_msgs/JointState. No motion command is implemented."
        )
    )
    parser.add_argument(
        "--port",
        default="auto",
        help="Serial device, hidraw device, or auto (prefer /dev/arm_bus, then Hiwonder HID).",
    )
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--ids", type=parse_ids, default=DEFAULT_IDS)
    parser.add_argument("--rate", type=float, default=8.0)
    parser.add_argument("--timeout", type=float, default=0.25)
    parser.add_argument(
        "--joint-state-topic",
        default="/joint_states",
        help="JointState output topic; use /arm_bus/measured_joint_states during slider calibration.",
    )
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--once", action="store_true", help="Read once, print JSON, and exit without ROS.")
    parser.add_argument(
        "--unload-on-start",
        action="store_true",
        help="Explicitly unload IDs before polling so the supported arm can be moved by hand.",
    )
    parser.add_argument(
        "--unload-ids",
        type=parse_ids,
        default=None,
        help="Subset to unload while continuing to read all --ids (for example: 4 or 2,3).",
    )
    parser.add_argument(
        "--confirm-unload",
        default="",
        help=f"Required literal for unloading: {UNLOAD_CONFIRMATION}",
    )
    return parser


def open_serial(args: argparse.Namespace):
    selected = args.port
    if selected == "auto":
        if Path("/dev/arm_bus").exists():
            selected = "/dev/arm_bus"
        elif Path("/dev/arm_hid").exists():
            selected = "/dev/arm_hid"
        else:
            selected = str(find_hiwonder_hidraw())
    args.selected_port = selected

    if Path(selected).name.startswith("hidraw") or selected == "/dev/arm_hid":
        return HidRawPort(selected)

    import serial

    return serial.Serial(
        port=selected,
        baudrate=args.baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=min(args.timeout, 0.05),
        write_timeout=args.timeout,
    )


def maybe_unload(port, args: argparse.Namespace) -> None:
    if not args.unload_on_start:
        return
    if args.confirm_unload != UNLOAD_CONFIRMATION:
        raise RuntimeError(
            "unload refused: support the arm, then pass "
            f"--confirm-unload {UNLOAD_CONFIRMATION}"
        )
    packet = build_unload_packet(args.unload_ids or args.ids)
    written = port.write(packet)
    if written != len(packet):
        raise IOError(f"short unload write: {written}/{len(packet)} bytes")
    port.flush()
    time.sleep(0.1)


def sample(port, args: argparse.Namespace, calibration: ArmJointCalibration) -> dict[str, object]:
    result = read_positions(port, args.ids, timeout_s=args.timeout)
    joints = calibration.pulses_to_urdf_radians(result.positions)
    return {
        "timestamp_unix": time.time(),
        "port": args.selected_port,
        "positions": result.positions,
        "joints_rad": joints,
        "request_hex": result.request.hex(),
        "response_hex": result.response.hex(),
        "elapsed_ms": round(result.elapsed_s * 1000.0, 3),
    }


def run_once(args: argparse.Namespace) -> int:
    calibration = ArmJointCalibration.from_file(args.calibration)
    with open_serial(args) as port:
        maybe_unload(port, args)
        print(json.dumps(sample(port, args, calibration), ensure_ascii=False, indent=2))
    return 0


def run_ros(args: argparse.Namespace, ros_args: list[str]) -> int:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    if args.rate <= 0.0 or args.rate > 50.0:
        raise ValueError("rate must be in (0, 50]")

    calibration = ArmJointCalibration.from_file(args.calibration)
    port = open_serial(args)
    maybe_unload(port, args)
    rclpy.init(args=ros_args)

    class ArmBusStateBridge(Node):
        def __init__(self) -> None:
            super().__init__("arm_bus_servo_state_bridge")
            self.joint_pub = self.create_publisher(JointState, args.joint_state_topic, 20)
            self.raw_pub = self.create_publisher(String, "/arm_bus/raw_feedback", 20)
            self.failures = 0
            self.timer = self.create_timer(1.0 / args.rate, self.poll)
            self.get_logger().info(
                f"Read-only feedback: {args.selected_port}, IDs={args.ids}, "
                f"rate={args.rate:.1f}Hz, joint_topic={args.joint_state_topic}"
            )

        def poll(self) -> None:
            try:
                data = sample(port, args, calibration)
            except Exception as exc:
                self.failures += 1
                if self.failures == 1 or self.failures % 20 == 0:
                    self.get_logger().error(f"feedback read failed ({self.failures}): {exc}")
                return

            self.failures = 0
            joints = data["joints_rad"]
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(JOINT_NAMES)
            message.position = [float(joints[name]) for name in JOINT_NAMES]
            self.joint_pub.publish(message)

            raw = String()
            raw.data = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
            self.raw_pub.publish(raw)

    node = ArmBusStateBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        port.close()
        rclpy.shutdown()
    return 0


def main() -> int:
    parser = build_parser()
    args, ros_args = parser.parse_known_args()
    if args.once:
        if ros_args:
            parser.error(f"unknown arguments: {' '.join(ros_args)}")
        return run_once(args)
    return run_ros(args, ros_args)


if __name__ == "__main__":
    raise SystemExit(main())
