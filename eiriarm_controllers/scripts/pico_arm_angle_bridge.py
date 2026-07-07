#!/usr/bin/env python3
"""Bridge Pico/XR UDP packets to Cartesian pose and arm-angle point targets."""

import argparse
import json
import math
import select
import socket
import threading
import time
from dataclasses import dataclass, field

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# Pico/OpenXR uses +X right, +Y up, and -Z forward.  The robot base follows
# ROS convention: +X forward, +Y left, +Z up.
DEFAULT_AXIS_MAP = "x=-z,y=-x,z=y"
ARM_READYPOSE = [
    0.0, 0.0, 0.0, -1.5708, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, -1.5708, 0.0, 0.0, 0.0,
]
WAIST_READYPOSE = [
    math.radians(45.0),
    math.radians(90.0),
    math.radians(135.0),
    0.0,
]


def parse_axis_map(spec):
    mat = np.zeros((3, 3), dtype=float)
    axis_index = {"x": 0, "y": 1, "z": 2}
    for item in spec.split(","):
        lhs, rhs = item.split("=")
        lhs = lhs.strip().lower()
        rhs = rhs.strip().lower()
        sign = -1.0 if rhs.startswith("-") else 1.0
        rhs_axis = rhs[1:] if rhs.startswith("-") else rhs
        mat[axis_index[lhs], axis_index[rhs_axis]] = sign
    if np.linalg.matrix_rank(mat) != 3:
        raise ValueError(f"Invalid axis map: {spec}")
    return mat


def quat_normalize(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return q / n


def quat_to_mat(q):
    x, y, z, w = quat_normalize(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(m):
    m = np.asarray(m, dtype=float)
    tr = float(np.trace(m))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return quat_normalize([
            (m[2, 1] - m[1, 2]) / s,
            (m[0, 2] - m[2, 0]) / s,
            (m[1, 0] - m[0, 1]) / s,
            0.25 * s,
        ])
    idx = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    if idx == 0:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        return quat_normalize([0.25 * s, (m[0, 1] + m[1, 0]) / s,
                               (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s])
    if idx == 1:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        return quat_normalize([(m[0, 1] + m[1, 0]) / s, 0.25 * s,
                               (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s])
    s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
    return quat_normalize([(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s,
                           0.25 * s, (m[1, 0] - m[0, 1]) / s])


def quat_angle(q1, q2):
    q1 = quat_normalize(q1)
    q2 = quat_normalize(q2)
    dot = abs(float(np.dot(q1, q2)))
    dot = max(-1.0, min(1.0, dot))
    return 2.0 * math.acos(dot)


def pose_msg_to_arrays(msg):
    p = msg.pose.position
    q = msg.pose.orientation
    return np.array([p.x, p.y, p.z], dtype=float), np.array([q.x, q.y, q.z, q.w], dtype=float)


def xr_pose_arrays(pose):
    if pose is None or len(pose) < 7:
        return None, None
    return np.array(pose[:3], dtype=float), quat_normalize(pose[3:7])


@dataclass
class ArmState:
    robot_pos: np.ndarray | None = None
    robot_quat: np.ndarray | None = None
    active: bool = False
    ref_robot_pos: np.ndarray | None = None
    ref_robot_quat: np.ndarray | None = None
    ref_xr_pos: np.ndarray | None = None
    ref_xr_quat: np.ndarray | None = None
    ref_tracker_pos: np.ndarray | None = None
    tracker_filtered_pos: np.ndarray | None = None
    last_accepted_xr_pos_robot: np.ndarray | None = None
    last_accepted_xr_quat: np.ndarray | None = None
    last_accepted_tracker_vector: np.ndarray | None = None
    last_accepted_time: float | None = None
    rejected_input_frames: int = 0
    last_grip: float = 0.0
    selected_tracker_serial: str = ""
    last_publish_time: float = field(default_factory=time.time)


class PicoArmAngleBridge(Node):
    def __init__(self, args):
        super().__init__("pico_arm_angle_bridge")
        self.args = args
        self.axis_map = parse_axis_map(args.axis_map)
        self.tracker_axis_map = parse_axis_map(args.tracker_axis_map)
        self.hand_scale = args.vr_scale * (args.hand_scale if args.hand_scale is not None else args.scale)
        self.tracker_vector_scale = (
            args.vr_scale *
            (args.tracker_vector_scale if args.tracker_vector_scale is not None else args.tracker_scale)
        )
        self.left = ArmState(selected_tracker_serial=args.left_tracker_serial)
        self.right = ArmState(selected_tracker_serial=args.right_tracker_serial)
        self.prev_b = False
        self.last_tracker_keys = None

        self.left_pose_pub = self.create_publisher(PoseStamped, "/cartesian_position_controller/left_target_pose", 10)
        self.right_pose_pub = self.create_publisher(PoseStamped, "/cartesian_position_controller/right_target_pose", 10)
        self.left_hand_pub = self.create_publisher(PointStamped, "/cartesian_position_controller/left_hand_point", 10)
        self.right_hand_pub = self.create_publisher(PointStamped, "/cartesian_position_controller/right_hand_point", 10)
        self.left_tracker_pub = self.create_publisher(PointStamped, "/cartesian_position_controller/left_tracker_point", 10)
        self.right_tracker_pub = self.create_publisher(PointStamped, "/cartesian_position_controller/right_tracker_point", 10)
        self.left_reset_pub = self.create_publisher(Bool, "/cartesian_position_controller/left_arm_angle_reset", 10)
        self.right_reset_pub = self.create_publisher(Bool, "/cartesian_position_controller/right_arm_angle_reset", 10)
        self.homing_pub = self.create_publisher(String, "/cartesian_position_controller/joint_homing", 10)
        self.joint_pub = self.create_publisher(JointTrajectory, "/joint_position_command", 10)
        self.waist_joint_pub = self.create_publisher(JointTrajectory, "/waist_controller/joint_command", 10)
        self.waist_tracker_pub = self.create_publisher(PoseStamped, "/waist_controller/tracker_pose", 10)
        self.waist_grip_pub = self.create_publisher(Bool, "/waist_controller/grip_active", 10)
        self.vr_input_status_pub = self.create_publisher(String, "/pico_arm_angle_bridge/vr_input_status", 10)

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(PoseStamped, "/cartesian_position_controller/left_cartesian_state", self._left_state_cb, qos)
        self.create_subscription(PoseStamped, "/cartesian_position_controller/right_cartesian_state", self._right_state_cb, qos)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((args.bind, args.port))
        self.sock.setblocking(False)
        self.timer = self.create_timer(1.0 / max(args.rate, 1.0), self._timer_cb)

        self.get_logger().info(
            f"Pico arm-angle bridge listening on {args.bind}:{args.port}; "
            f"left tracker={args.left_tracker_serial or '<first>'}, "
            f"right tracker={args.right_tracker_serial or '<second>'}, "
            f"waist tracker={args.waist_tracker_serial or '<disabled>'}")
        self.get_logger().info(
            f"axis_map={args.axis_map}, tracker_axis_map={args.tracker_axis_map}")
        self.get_logger().info(
            f"vr_scale={args.vr_scale:.3f}, hand_scale={self.hand_scale:.3f}, "
            f"tracker_vector_scale={self.tracker_vector_scale:.3f}")

    def _left_state_cb(self, msg):
        self.left.robot_pos, self.left.robot_quat = pose_msg_to_arrays(msg)

    def _right_state_cb(self, msg):
        self.right.robot_pos, self.right.robot_quat = pose_msg_to_arrays(msg)

    def _publish_pose(self, pub, pos, quat):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = [float(x) for x in pos]
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = [float(x) for x in quat_normalize(quat)]
        pub.publish(msg)

    def _publish_point(self, pub, pos):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.point.x, msg.point.y, msg.point.z = [float(x) for x in pos]
        pub.publish(msg)

    def _publish_reset(self, pub):
        msg = Bool()
        msg.data = True
        pub.publish(msg)

    def _tracker_pose(self, packet, side):
        trackers = packet.get("trackers", {})
        if not trackers:
            return None
        serial = self.args.left_tracker_serial if side == "left" else self.args.right_tracker_serial
        if serial:
            item = trackers.get(serial)
            return item.get("pose") if item else None
        keys = sorted(trackers.keys())
        index = 0 if side == "left" else 1
        if len(keys) <= index:
            return None
        return trackers[keys[index]].get("pose")

    def _tracker_serial_for_side(self, packet, side):
        trackers = packet.get("trackers", {})
        if not trackers:
            return ""
        serial = self.args.left_tracker_serial if side == "left" else self.args.right_tracker_serial
        if serial:
            return serial if serial in trackers else ""
        keys = sorted(trackers.keys())
        index = 0 if side == "left" else 1
        return keys[index] if len(keys) > index else ""

    def _tracker_pose_by_serial(self, packet, serial):
        if not serial:
            return None
        item = packet.get("trackers", {}).get(serial)
        return item.get("pose") if item else None

    def _filter_tracker(self, arm, tracker_pos):
        alpha = max(0.0, min(1.0, self.args.tracker_filter_alpha))
        if alpha >= 1.0 or arm.tracker_filtered_pos is None:
            arm.tracker_filtered_pos = np.array(tracker_pos, dtype=float)
        else:
            arm.tracker_filtered_pos = arm.tracker_filtered_pos + alpha * (tracker_pos - arm.tracker_filtered_pos)
        return arm.tracker_filtered_pos

    def _publish_hold(self, arm, pose_pub):
        if arm.robot_pos is not None and arm.robot_quat is not None:
            self._publish_pose(pose_pub, arm.robot_pos, arm.robot_quat)

    def _publish_vr_status(self, side, state, reason):
        msg = String()
        msg.data = f"{side} {state}: {reason}"
        self.vr_input_status_pub.publish(msg)

    def _reset_input_guard(self, arm):
        arm.last_accepted_xr_pos_robot = None
        arm.last_accepted_xr_quat = None
        arm.last_accepted_tracker_vector = None
        arm.last_accepted_time = None
        arm.rejected_input_frames = 0

    def _accept_input_sample(self, arm, xr_pos_robot, xr_quat, tracker_vector):
        arm.last_accepted_xr_pos_robot = np.array(xr_pos_robot, dtype=float)
        arm.last_accepted_xr_quat = np.array(xr_quat, dtype=float)
        arm.last_accepted_tracker_vector = (
            None if tracker_vector is None else np.array(tracker_vector, dtype=float)
        )
        arm.last_accepted_time = time.time()
        arm.rejected_input_frames = 0

    def _input_jump_reason(self, side, arm, xr_pos_robot, xr_quat, tracker_vector):
        if not self.args.vr_jump_guard_enabled:
            return ""
        if arm.last_accepted_xr_pos_robot is None or arm.last_accepted_xr_quat is None:
            return ""

        now = time.time()
        dt = max(1e-3, now - (arm.last_accepted_time or now))
        pos_step = float(np.linalg.norm(xr_pos_robot - arm.last_accepted_xr_pos_robot))
        pos_speed = pos_step / dt
        angle_step = quat_angle(xr_quat, arm.last_accepted_xr_quat)
        angle_speed = angle_step / dt

        reasons = []
        if pos_step > self.args.max_vr_position_step:
            reasons.append(f"controller_pos_step={pos_step:.3f}m")
        if pos_speed > self.args.max_vr_linear_speed:
            reasons.append(f"controller_speed={pos_speed:.3f}m/s")
        if angle_step > math.radians(self.args.max_vr_angle_step_deg):
            reasons.append(f"controller_angle_step={math.degrees(angle_step):.1f}deg")
        if angle_speed > math.radians(self.args.max_vr_angular_speed_deg):
            reasons.append(f"controller_angular_speed={math.degrees(angle_speed):.1f}deg/s")

        if tracker_vector is not None and arm.last_accepted_tracker_vector is not None:
            tracker_step = float(np.linalg.norm(tracker_vector - arm.last_accepted_tracker_vector))
            tracker_speed = tracker_step / dt
            if tracker_step > self.args.max_tracker_vector_step:
                reasons.append(f"tracker_vector_step={tracker_step:.3f}m")
            if tracker_speed > self.args.max_tracker_vector_speed:
                reasons.append(f"tracker_vector_speed={tracker_speed:.3f}m/s")

        if not reasons:
            return ""

        arm.rejected_input_frames += 1
        reason = ", ".join(reasons)
        if arm.rejected_input_frames == 1:
            self._publish_vr_status(side, "reject", reason)
        elif arm.rejected_input_frames % max(1, self.args.vr_reject_log_every) == 0:
            self._publish_vr_status(side, "reject", f"{reason}, consecutive={arm.rejected_input_frames}")
        return reason

    def _handle_b_button(self, packet):
        b = bool(packet.get("buttons", {}).get("B", False))
        if b and not self.prev_b:
            thread = threading.Thread(target=self._readypose_worker, name="pico_readypose", daemon=True)
            thread.start()
        self.prev_b = b

    def _handle_waist_tracker(self, packet):
        if not self.args.waist_tracker_serial:
            return
        ctrl = packet.get("controllers", {}).get(self.args.waist_grip_side, {})
        grip_active = float(ctrl.get("grip", 0.0)) >= self.args.grip_threshold
        grip_msg = Bool()
        grip_msg.data = bool(grip_active)
        self.waist_grip_pub.publish(grip_msg)

        pose = self._tracker_pose_by_serial(packet, self.args.waist_tracker_serial)
        pos, quat = xr_pose_arrays(pose)
        if pos is None:
            return

        r_robot = self.axis_map @ quat_to_mat(quat) @ self.axis_map.T
        q_robot = mat_to_quat(r_robot)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        p_robot = self.axis_map @ pos
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = [float(x) for x in p_robot]
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = [float(x) for x in q_robot]
        self.waist_tracker_pub.publish(msg)

    def _readypose_worker(self):
        try:
            import subprocess
            subprocess.run(
                ["ros2", "control", "switch_controllers",
                 "--activate", "gravity_compensation_controller", "joint_position_controller",
                 "--deactivate", "cartesian_position_controller"],
                check=False,
                timeout=5.0,
            )
            msg = JointTrajectory()
            msg.joint_names = [
                "left_joint_0", "left_joint_1", "left_joint_2", "left_joint_3", "left_joint_4", "left_joint_5", "left_joint_6",
                "right_joint_0", "right_joint_1", "right_joint_2", "right_joint_3", "right_joint_4", "right_joint_5", "right_joint_6",
            ]
            point = JointTrajectoryPoint()
            point.positions = ARM_READYPOSE
            point.time_from_start.sec = 2
            msg.points = [point]

            waist_msg = JointTrajectory()
            waist_msg.joint_names = [
                "joint1", "joint2", "waist_pitch_joint", "waist_yaw_joint",
            ]
            waist_point = JointTrajectoryPoint()
            waist_point.positions = WAIST_READYPOSE
            waist_point.time_from_start.sec = 3
            waist_msg.points = [waist_point]

            grip_msg = Bool()
            grip_msg.data = False
            for _ in range(10):
                self.waist_grip_pub.publish(grip_msg)
                self.joint_pub.publish(msg)
                self.waist_joint_pub.publish(waist_msg)
                time.sleep(0.05)
            time.sleep(3.0)
            subprocess.run(
                ["ros2", "control", "switch_controllers",
                 "--activate", "gravity_compensation_controller", "cartesian_position_controller",
                 "--deactivate", "joint_position_controller"],
                check=False,
                timeout=5.0,
            )
            self.left.active = False
            self.right.active = False
        except Exception as exc:
            self.get_logger().warn(f"readypose failed: {exc}")

    def _handle_arm(self, side, arm, packet, pose_pub, hand_pub, tracker_pub, reset_pub):
        ctrl = packet.get("controllers", {}).get(side, {})
        xr_pos, xr_quat = xr_pose_arrays(ctrl.get("pose"))
        if xr_pos is None:
            return

        grip = float(ctrl.get("grip", 0.0))
        grip_active = grip >= self.args.grip_threshold
        robot_ready = arm.robot_pos is not None and arm.robot_quat is not None

        if not grip_active:
            if arm.active:
                self._publish_hold(arm, pose_pub)
            arm.active = False
            arm.ref_robot_pos = None
            arm.ref_robot_quat = None
            arm.ref_xr_pos = None
            arm.ref_xr_quat = None
            arm.ref_tracker_pos = None
            arm.tracker_filtered_pos = None
            self._reset_input_guard(arm)
            arm.last_grip = grip
            return

        if not robot_ready:
            return

        tracker_pose = self._tracker_pose(packet, side)
        tracker_serial = self._tracker_serial_for_side(packet, side)
        tracker_vector = None
        if tracker_pose is not None and len(tracker_pose) >= 3:
            tracker_xr_pos = np.array(tracker_pose[:3], dtype=float)
            # The controller needs the human forearm direction:
            #   d_ht_robot = R_vr_to_robot * (p_tracker_vr - p_hand_vr)
            # not the tracker displacement since grip activation.
            tracker_vector = self.tracker_axis_map @ (tracker_xr_pos - xr_pos)
            tracker_vector = self._filter_tracker(arm, tracker_vector)

        xr_pos_robot = self.axis_map @ xr_pos

        if not arm.active:
            self._publish_reset(reset_pub)
            arm.active = True
            arm.ref_robot_pos = np.array(arm.robot_pos, dtype=float)
            arm.ref_robot_quat = np.array(arm.robot_quat, dtype=float)
            arm.ref_xr_pos = xr_pos_robot
            arm.ref_xr_quat = xr_quat
            arm.ref_tracker_pos = None
            self.get_logger().info(
                f"{side} grip active; tracker serial="
                f"{tracker_serial or '<none/missing>'}")
        else:
            reason = self._input_jump_reason(side, arm, xr_pos_robot, xr_quat, tracker_vector)
            if reason:
                arm.last_grip = grip
                return

        delta_pos = (xr_pos_robot - arm.ref_xr_pos) * self.hand_scale
        target_pos = arm.ref_robot_pos + delta_pos

        r_delta_xr = quat_to_mat(xr_quat) @ quat_to_mat(arm.ref_xr_quat).T
        r_delta_robot = self.axis_map @ r_delta_xr @ self.axis_map.T
        target_quat = mat_to_quat(r_delta_robot @ quat_to_mat(arm.ref_robot_quat))

        self._publish_pose(pose_pub, target_pos, target_quat)
        self._publish_point(hand_pub, target_pos)

        if tracker_vector is not None:
            # Publish a synthetic robot-frame tracker point. Its absolute
            # position is intentionally anchored at the target hand; only
            # tracker - hand is used by the controller.
            self._publish_point(
                tracker_pub,
                target_pos + tracker_vector * self.tracker_vector_scale)

        self._accept_input_sample(arm, xr_pos_robot, xr_quat, tracker_vector)
        arm.last_grip = grip

    def _timer_cb(self):
        latest = None
        while True:
            readable, _, _ = select.select([self.sock], [], [], 0.0)
            if not readable:
                break
            try:
                data, _ = self.sock.recvfrom(65535)
                latest = json.loads(data.decode("utf-8"))
            except Exception as exc:
                self.get_logger().warn(f"Bad Pico UDP packet: {exc}")
        if latest is None:
            return

        tracker_keys = sorted(latest.get("trackers", {}).keys())
        if tracker_keys != self.last_tracker_keys:
            self.get_logger().info(f"available motion trackers: {tracker_keys}")
            if self.args.left_tracker_serial or self.args.right_tracker_serial:
                self.get_logger().info(
                    f"requested trackers: left={self.args.left_tracker_serial or '<auto>'}, "
                    f"right={self.args.right_tracker_serial or '<auto>'}")
            self.last_tracker_keys = tracker_keys

        self._handle_b_button(latest)
        self._handle_waist_tracker(latest)
        self._handle_arm(
            "left", self.left, latest,
            self.left_pose_pub, self.left_hand_pub, self.left_tracker_pub,
            self.left_reset_pub)
        self._handle_arm(
            "right", self.right, latest,
            self.right_pose_pub, self.right_hand_pub, self.right_tracker_pub,
            self.right_reset_pub)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=15050)
    parser.add_argument("--rate", type=float, default=60.0)
    parser.add_argument("--scale", type=float, default=1.0)
    parser.add_argument("--tracker-scale", type=float, default=1.0)
    parser.add_argument("--vr-scale", type=float, default=1.0)
    parser.add_argument("--hand-scale", type=float, default=None)
    parser.add_argument("--tracker-vector-scale", type=float, default=None)
    parser.add_argument("--tracker-filter-alpha", type=float, default=0.25)
    parser.add_argument("--grip-threshold", type=float, default=0.9)
    parser.add_argument("--axis-map", default=DEFAULT_AXIS_MAP)
    parser.add_argument("--tracker-axis-map", default=DEFAULT_AXIS_MAP)
    parser.add_argument("--left-tracker-serial", default="")
    parser.add_argument("--right-tracker-serial", default="")
    parser.add_argument("--waist-tracker-serial", default="")
    parser.add_argument("--waist-grip-side", choices=["left", "right"], default="right")
    parser.add_argument("--vr-jump-guard-enabled", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--max-vr-position-step", type=float, default=0.12)
    parser.add_argument("--max-vr-linear-speed", type=float, default=2.0)
    parser.add_argument("--max-vr-angle-step-deg", type=float, default=45.0)
    parser.add_argument("--max-vr-angular-speed-deg", type=float, default=720.0)
    parser.add_argument("--max-tracker-vector-step", type=float, default=0.12)
    parser.add_argument("--max-tracker-vector-speed", type=float, default=2.0)
    parser.add_argument("--vr-reject-log-every", type=int, default=30)
    args = parser.parse_args()

    rclpy.init()
    node = PicoArmAngleBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
