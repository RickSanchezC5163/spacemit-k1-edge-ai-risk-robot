#!/usr/bin/env python3
"""Continuously preview a MoveIt path to a point diagonally behind a detected block.

RViz simulation only: this node never publishes joint commands, never executes a
trajectory, and never opens a serial device.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PointStamped, Pose
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    DisplayTrajectory,
    JointConstraint,
    PositionConstraint,
)
from moveit_msgs.srv import GetMotionPlan
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CALIBRATION_CONFIG = ROOT / "configs" / "arm_d435_visual_servo_config.json"
JOINT_NAMES = ["j1", "j2", "j3", "j4"]
HOME = {"j1": 0.415948, "j2": -1.5708, "j3": 1.92, "j4": -0.636802}
BASE_FIXED = ((0.03, 0.0, 0.0), (0.0, -1.5708, 0.0))
JOINT_KINEMATICS = (
    ((0.0466, -0.078476, -0.046289), (0.0, 1.5708, 0.0), (0.0, 0.0, -1.0)),
    ((0.025109, 0.011696, 0.0466), (0.0, 0.0, 0.0), (-0.90648, -0.42225, 0.0)),
    ((-0.067934, 0.025532, 0.17282), (0.0, 0.0, 0.0), (-0.90648, -0.42225, 0.0)),
    ((0.042971, 0.040611, 0.033065), (0.0, 0.0, 0.0), (0.90648, 0.42225, 0.0)),
)
TIP_OFFSET = (-0.100, 0.118, 0.105)


def distance(a: Point, b: Point) -> float:
    return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)


def select_joint_path_waypoint_indices(points, max_waypoints: int) -> list[int]:
    count = len(points)
    if count <= max_waypoints:
        return list(range(count))
    if max_waypoints < 2:
        raise ValueError("max_waypoints must be at least 2")

    cumulative = [0.0]
    for previous, current in zip(points, points[1:]):
        step = math.sqrt(
            sum(
                (float(current_value) - float(previous_value)) ** 2
                for previous_value, current_value in zip(
                    previous.positions, current.positions
                )
            )
        )
        cumulative.append(cumulative[-1] + step)
    total = cumulative[-1]
    if total <= 1e-9:
        return [0, count - 1]

    indices = {0, count - 1}
    for slot in range(1, max_waypoints - 1):
        target = total * slot / (max_waypoints - 1)
        candidate = min(
            range(1, count - 1),
            key=lambda index: abs(cumulative[index] - target),
        )
        indices.add(candidate)
    return sorted(indices)


def maximum_candidate_joint_step(points, indices: list[int]) -> float:
    maximum = 0.0
    for previous_index, current_index in zip(indices, indices[1:]):
        previous = points[previous_index]
        current = points[current_index]
        maximum = max(
            maximum,
            max(
                abs(float(current_value) - float(previous_value))
                for previous_value, current_value in zip(
                    previous.positions, current.positions
                )
            ),
        )
    return maximum


def matrix_multiply(a, b):
    return [[sum(a[row][k] * b[k][col] for k in range(4)) for col in range(4)] for row in range(4)]


def transform_matrix(xyz, rotation):
    return [
        [rotation[0][0], rotation[0][1], rotation[0][2], xyz[0]],
        [rotation[1][0], rotation[1][1], rotation[1][2], xyz[1]],
        [rotation[2][0], rotation[2][1], rotation[2][2], xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def rpy_rotation(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def axis_rotation(axis, angle):
    norm = math.sqrt(sum(value * value for value in axis))
    x, y, z = (value / norm for value in axis)
    c, s, one_minus_c = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [
        [c + x * x * one_minus_c, x * y * one_minus_c - z * s, x * z * one_minus_c + y * s],
        [y * x * one_minus_c + z * s, c + y * y * one_minus_c, y * z * one_minus_c - x * s],
        [z * x * one_minus_c - y * s, z * y * one_minus_c + x * s, c + z * z * one_minus_c],
    ]


def tcp_point(joints: dict[str, float]) -> Point:
    xyz, rpy = BASE_FIXED
    result = transform_matrix(xyz, rpy_rotation(*rpy))
    for joint_name, (origin, origin_rpy, axis) in zip(JOINT_NAMES, JOINT_KINEMATICS):
        result = matrix_multiply(result, transform_matrix(origin, rpy_rotation(*origin_rpy)))
        result = matrix_multiply(result, transform_matrix((0.0, 0.0, 0.0), axis_rotation(axis, joints[joint_name])))
    result = matrix_multiply(result, transform_matrix(TIP_OFFSET, rpy_rotation(0.0, 0.0, 0.0)))
    return Point(x=result[0][3], y=result[1][3], z=result[2][3])


class LiveBlockRearApproachPreview(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("live_block_rear_approach_preview")
        self.args = args
        self.latest_object: Point | None = None
        self.last_planned_target: Point | None = None
        self.pending_target: Point | None = None
        self.plan_future = None
        self.last_plan_started = 0.0
        self.joints = dict(HOME)
        self.last_path_points: list[Point] = []
        self.last_path_target: Point | None = None
        self.execution_candidate_indices: list[int] = []
        self.execution_candidate_joints: list[list[float]] = []
        self.execution_candidate_max_step_rad = 0.0
        self.detection_to_fk_correction = self.load_target_correction()

        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.create_subscription(PointStamped, args.point_topic, self.on_object, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_state, 20)
        self.display_pub = self.create_publisher(DisplayTrajectory, "/display_planned_path", 10)
        self.status_pub = self.create_publisher(String, "/block_rear_approach/status", 10)

        marker_qos = QoSProfile(depth=1)
        marker_qos.reliability = ReliabilityPolicy.RELIABLE
        marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.marker_pub = self.create_publisher(MarkerArray, args.marker_topic, marker_qos)
        self.timer = self.create_timer(0.2, self.tick)

    def load_target_correction(self) -> tuple[float, float, float]:
        if not self.args.use_detection_tcp_calibration:
            return (0.0, 0.0, 0.0)
        config = json.loads(self.args.calibration_config.read_text(encoding="utf-8"))
        calibration = config.get("planning_target_calibration") or {}
        if calibration.get("calibrated") is not True:
            raise RuntimeError("planning_target_calibration is not calibrated")
        if calibration.get("frame_id") != self.args.frame_id:
            raise RuntimeError("planning target calibration frame does not match planner frame")
        values = calibration["detected_block_to_reachable_fk_tip_offset_m"]
        if len(values) != 3:
            raise RuntimeError("planning target correction must contain xyz")
        return tuple(float(value) for value in values)

    def on_object(self, msg: PointStamped) -> None:
        self.latest_object = Point(x=msg.point.x, y=msg.point.y, z=msg.point.z)
        target = self.target_for(self.latest_object)
        if self.last_path_target is not None and distance(target, self.last_path_target) >= self.args.replan_distance_m:
            self.last_path_points = []
            self.last_path_target = None
            self.execution_candidate_indices = []
            self.execution_candidate_joints = []
            self.execution_candidate_max_step_rad = 0.0
        self.publish_markers(self.latest_object, target, "WAITING")

    def on_joint_state(self, msg: JointState) -> None:
        for name, value in zip(msg.name, msg.position):
            if name in self.joints:
                self.joints[name] = float(value)

    def target_for(self, object_point: Point) -> Point:
        correction = self.detection_to_fk_correction
        return Point(
            x=object_point.x + correction[0] + self.args.offset_x_m,
            y=object_point.y + correction[1] + self.args.offset_y_m,
            z=object_point.z + correction[2] + self.args.offset_z_m,
        )

    def calibrated_grasp_for(self, object_point: Point) -> Point:
        correction = self.detection_to_fk_correction
        return Point(
            x=object_point.x + correction[0],
            y=object_point.y + correction[1],
            z=object_point.z + correction[2],
        )

    def tick(self) -> None:
        if self.latest_object is None or self.plan_future is not None:
            return
        now = time.monotonic()
        if now - self.last_plan_started < self.args.min_replan_period_s:
            return
        target = self.target_for(self.latest_object)
        if self.last_planned_target is not None and distance(target, self.last_planned_target) < self.args.replan_distance_m:
            return
        if not self.plan_client.service_is_ready():
            self.plan_client.wait_for_service(timeout_sec=0.05)
            return
        self.start_plan(target)

    def start_plan(self, target: Point) -> None:
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = self.args.group
        motion.pipeline_id = self.args.pipeline_id
        motion.num_planning_attempts = self.args.attempts
        motion.allowed_planning_time = self.args.allowed_planning_time_s
        motion.planner_id = self.args.planner_id
        motion.workspace_parameters.header.frame_id = self.args.frame_id
        motion.workspace_parameters.min_corner.x = -1.0
        motion.workspace_parameters.min_corner.y = -1.0
        motion.workspace_parameters.min_corner.z = -1.0
        motion.workspace_parameters.max_corner.x = 1.0
        motion.workspace_parameters.max_corner.y = 1.0
        motion.workspace_parameters.max_corner.z = 1.0
        # Let move_group merge against its complete monitored state (including
        # the fixed virtual joint) instead of sending a partial robot state.
        motion.start_state.is_diff = True

        constraints = Constraints()
        constraints.name = "live_block_rear_above_3cm_y_3cm_z"
        position = PositionConstraint()
        position.header.frame_id = self.args.frame_id
        position.link_name = self.args.tip_link
        position.weight = 1.0
        region = BoundingVolume()
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [self.args.position_tolerance_m]
        pose = Pose()
        pose.position = target
        pose.orientation.w = 1.0
        region.primitives = [sphere]
        region.primitive_poses = [pose]
        position.constraint_region = region
        constraints.position_constraints = [position]

        joint_constraints = []
        if self.args.j3_min_rad is not None or self.args.j3_max_rad is not None:
            lower = (
                self.args.j3_min_rad
                if self.args.j3_min_rad is not None
                else -math.pi
            )
            upper = (
                self.args.j3_max_rad
                if self.args.j3_max_rad is not None
                else math.pi
            )
            envelope = JointConstraint()
            envelope.joint_name = "j3"
            envelope.position = (lower + upper) / 2.0
            envelope.tolerance_below = envelope.position - lower
            envelope.tolerance_above = upper - envelope.position
            envelope.weight = 1.0
            joint_constraints.append(envelope)

        if self.args.lock_j4:
            lock = JointConstraint()
            lock.joint_name = "j4"
            lock.position = self.joints["j4"]
            lock.tolerance_above = self.args.j4_tolerance_rad
            lock.tolerance_below = self.args.j4_tolerance_rad
            lock.weight = 1.0
            joint_constraints.append(lock)
        elif self.args.j4_min_rad is not None or self.args.j4_max_rad is not None:
            lower = (
                self.args.j4_min_rad
                if self.args.j4_min_rad is not None
                else -math.pi
            )
            upper = (
                self.args.j4_max_rad
                if self.args.j4_max_rad is not None
                else math.pi
            )
            envelope = JointConstraint()
            envelope.joint_name = "j4"
            envelope.position = (lower + upper) / 2.0
            envelope.tolerance_below = envelope.position - lower
            envelope.tolerance_above = upper - envelope.position
            envelope.weight = 1.0
            joint_constraints.append(envelope)

        constraints.joint_constraints = joint_constraints
        motion.goal_constraints = [constraints]

        self.pending_target = Point(x=target.x, y=target.y, z=target.z)
        self.last_plan_started = time.monotonic()
        self.publish_markers(self.latest_object, target, "PLANNING")
        self.plan_future = self.plan_client.call_async(request)
        self.plan_future.add_done_callback(self.on_plan_complete)

    def on_plan_complete(self, future) -> None:
        target = self.pending_target
        self.pending_target = None
        self.plan_future = None
        if target is None or self.latest_object is None:
            return
        try:
            response = future.result().motion_plan_response
            code = int(response.error_code.val)
            point_count = len(response.trajectory.joint_trajectory.points)
            success = code == 1 and point_count > 0
        except Exception as exc:
            self.get_logger().error(f"planning call failed: {exc}")
            self.publish_status(False, target, -1, 0, str(exc))
            self.publish_markers(self.latest_object, target, "ERROR")
            return

        if success:
            display = DisplayTrajectory()
            display.model_id = "mechanical_arm_1"
            display.trajectory_start = response.trajectory_start
            display.trajectory = [response.trajectory]
            self.display_pub.publish(display)
            self.last_planned_target = Point(x=target.x, y=target.y, z=target.z)
            joint_trajectory = response.trajectory.joint_trajectory
            self.last_path_points = self.trajectory_tcp_points(joint_trajectory)
            self.last_path_target = Point(x=target.x, y=target.y, z=target.z)
            self.execution_candidate_indices = select_joint_path_waypoint_indices(
                joint_trajectory.points, self.args.execution_waypoints
            )
            self.execution_candidate_joints = [
                [round(float(value), 5) for value in joint_trajectory.points[index].positions]
                for index in self.execution_candidate_indices
            ]
            self.execution_candidate_max_step_rad = maximum_candidate_joint_step(
                joint_trajectory.points, self.execution_candidate_indices
            )
            state = "PLANNED"
        else:
            self.last_path_points = []
            self.last_path_target = None
            self.execution_candidate_indices = []
            self.execution_candidate_joints = []
            self.execution_candidate_max_step_rad = 0.0
            state = f"UNREACHABLE({code})"
        self.publish_markers(self.latest_object, target, state)
        self.publish_status(success, target, code, point_count, state)

    def trajectory_tcp_points(self, trajectory) -> list[Point]:
        names = list(trajectory.joint_names)
        result = []
        for trajectory_point in trajectory.points:
            joints = dict(self.joints)
            joints.update(zip(names, trajectory_point.positions))
            result.append(tcp_point(joints))
        return result

    def publish_status(self, success: bool, target: Point, code: int, points: int, state: str) -> None:
        correction = self.detection_to_fk_correction
        total_offset = (
            correction[0] + self.args.offset_x_m,
            correction[1] + self.args.offset_y_m,
            correction[2] + self.args.offset_z_m,
        )
        payload = {
            "state": state,
            "success": success,
            "target_xyz_m": [round(target.x, 4), round(target.y, 4), round(target.z, 4)],
            "detection_to_fk_correction_m": list(correction),
            "task_offset_xyz_m": [self.args.offset_x_m, self.args.offset_y_m, self.args.offset_z_m],
            "total_offset_xyz_m": list(total_offset),
            "horizontal_offset_m": round(math.hypot(self.args.offset_x_m, self.args.offset_y_m), 4),
            "spatial_offset_m": round(
                math.sqrt(
                    self.args.offset_x_m**2
                    + self.args.offset_y_m**2
                    + self.args.offset_z_m**2
                ),
                4,
            ),
            "moveit_error_code": code,
            "trajectory_points": points,
            "execution_candidate_points": len(self.execution_candidate_indices),
            "execution_candidate_indices": self.execution_candidate_indices,
            "execution_candidate_joint_positions_rad": self.execution_candidate_joints,
            "execution_candidate_max_joint_step_rad": round(
                self.execution_candidate_max_step_rad, 5
            ),
            "candidate_step_within_limit": (
                self.execution_candidate_max_step_rad
                <= self.args.execution_max_joint_step_rad
            ),
            "execution_max_joint_step_rad": self.args.execution_max_joint_step_rad,
            "hardware_execution_approved": False,
            "rviz_preview_only": True,
            "hardware_commands_sent": False,
        }
        self.status_pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(json.dumps(payload))

    def publish_markers(self, object_point: Point, target: Point, state: str) -> None:
        stamp = self.get_clock().now().to_msg()

        def sphere(marker_id: int, ns: str, point: Point, diameter: float, rgba) -> Marker:
            marker = Marker()
            marker.header.frame_id = self.args.frame_id
            marker.header.stamp = stamp
            marker.ns = ns
            marker.id = marker_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = point
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = diameter
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
            return marker

        calibrated_grasp = self.calibrated_grasp_for(object_point)
        x_offset_point = Point(x=target.x, y=object_point.y, z=object_point.z)
        xy_offset_point = Point(x=target.x, y=target.y, z=object_point.z)

        def component_line(marker_id: int, start: Point, end: Point, rgba) -> Marker:
            marker = Marker()
            marker.header.frame_id = self.args.frame_id
            marker.header.stamp = stamp
            marker.ns = "block_rear_approach_components"
            marker.id = marker_id
            marker.type = Marker.LINE_LIST
            marker.action = Marker.ADD
            marker.points = [start, end]
            marker.scale.x = 0.006
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
            return marker

        x_line = component_line(22, object_point, x_offset_point, (1.0, 0.1, 0.1, 1.0))
        y_line = component_line(28, x_offset_point, xy_offset_point, (0.1, 1.0, 0.2, 1.0))
        z_line = component_line(29, xy_offset_point, target, (0.15, 0.45, 1.0, 1.0))

        label = Marker()
        label.header.frame_id = self.args.frame_id
        label.header.stamp = stamp
        label.ns = "block_rear_approach"
        label.id = 23
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position = Point(x=target.x, y=target.y, z=target.z + 0.04)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.022
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = (
            f"3-AXIS TARGET {state}\n"
            f"dX={self.args.offset_x_m * 100.0:+.1f}  "
            f"dY={self.args.offset_y_m * 100.0:+.1f}  "
            f"dZ={self.args.offset_z_m * 100.0:+.1f} cm  "
            f"|d|={math.sqrt(self.args.offset_x_m**2 + self.args.offset_y_m**2 + self.args.offset_z_m**2) * 100.0:.2f} cm"
        )

        markers = [
            sphere(20, "block_rear_approach", object_point, 0.012, (1.0, 0.2, 0.1, 0.9)),
            sphere(21, "block_rear_approach", target, 0.024, (0.1, 1.0, 0.3, 1.0)),
            sphere(27, "block_rear_approach", calibrated_grasp, 0.014, (1.0, 0.1, 0.8, 0.95)),
            x_line,
            y_line,
            z_line,
            label,
        ]
        if self.last_path_points:
            path = Marker()
            path.header.frame_id = self.args.frame_id
            path.header.stamp = stamp
            path.ns = "block_rear_approach"
            path.id = 24
            path.type = Marker.LINE_STRIP
            path.action = Marker.ADD
            path.points = self.last_path_points
            path.scale.x = 0.004
            path.color.r, path.color.g, path.color.b, path.color.a = 0.0, 0.85, 1.0, 1.0
            markers.extend(
                [
                    path,
                    sphere(25, "block_rear_approach", self.last_path_points[0], 0.008, (0.1, 0.4, 1.0, 1.0)),
                    sphere(26, "block_rear_approach", self.last_path_points[-1], 0.008, (0.0, 0.85, 1.0, 1.0)),
                ]
            )
            candidate_points = Marker()
            candidate_points.header.frame_id = self.args.frame_id
            candidate_points.header.stamp = stamp
            candidate_points.ns = "execution_candidate_waypoints"
            candidate_points.id = 30
            candidate_points.type = Marker.SPHERE_LIST
            candidate_points.action = Marker.ADD
            candidate_points.points = [
                self.last_path_points[index]
                for index in self.execution_candidate_indices
                if index < len(self.last_path_points)
            ]
            candidate_points.scale.x = 0.014
            candidate_points.scale.y = 0.014
            candidate_points.scale.z = 0.014
            candidate_points.color.r = 1.0
            candidate_points.color.g = 0.55
            candidate_points.color.b = 0.0
            candidate_points.color.a = 1.0
            markers.append(candidate_points)
        else:
            for marker_id in (24, 25, 26, 30):
                marker = Marker()
                marker.header.frame_id = self.args.frame_id
                marker.header.stamp = stamp
                marker.ns = (
                    "execution_candidate_waypoints"
                    if marker_id == 30
                    else "block_rear_approach"
                )
                marker.id = marker_id
                marker.action = Marker.DELETE
                markers.append(marker)
        self.marker_pub.publish(MarkerArray(markers=markers))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--point-topic", default="/detected_block/point")
    parser.add_argument("--marker-topic", default="/detected_block/markers")
    parser.add_argument("--frame-id", default="base_link")
    parser.add_argument("--group", default="arm")
    parser.add_argument("--tip-link", default="link4_tip_link")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--pipeline-id", default="ompl")
    parser.add_argument("--offset-x-m", type=float, default=0.0)
    parser.add_argument("--offset-y-m", type=float, default=-0.03)
    parser.add_argument("--offset-z-m", type=float, default=0.03)
    parser.add_argument("--calibration-config", type=Path, default=DEFAULT_CALIBRATION_CONFIG)
    parser.add_argument(
        "--use-detection-tcp-calibration",
        action=argparse.BooleanOptionalAction,
        default=False,
    )
    parser.add_argument("--position-tolerance-m", type=float, default=0.012)
    parser.add_argument("--replan-distance-m", type=float, default=0.005)
    parser.add_argument("--min-replan-period-s", type=float, default=1.0)
    parser.add_argument("--attempts", type=int, default=8)
    parser.add_argument("--allowed-planning-time-s", type=float, default=2.0)
    parser.add_argument("--execution-waypoints", type=int, default=8)
    parser.add_argument("--execution-max-joint-step-rad", type=float, default=0.35)
    parser.add_argument("--lock-j4", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--j4-tolerance-rad", type=float, default=0.03)
    parser.add_argument("--j3-min-rad", type=float)
    parser.add_argument("--j3-max-rad", type=float)
    parser.add_argument("--j4-min-rad", type=float)
    parser.add_argument("--j4-max-rad", type=float)
    args = parser.parse_args()
    for name in ("j3", "j4"):
        lower = getattr(args, f"{name}_min_rad")
        upper = getattr(args, f"{name}_max_rad")
        if lower is not None and upper is not None and lower > upper:
            parser.error(f"--{name}-min-rad must not exceed --{name}-max-rad")
    return args


def main() -> int:
    rclpy.init()
    node = LiveBlockRearApproachPreview(parse_args())
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
