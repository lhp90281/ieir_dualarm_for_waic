#!/usr/bin/env python3
"""Print labeled arm-angle debug values at a human-readable rate."""

import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray


LABELS = [
    "phi_error",
    "desired_phi",
    "rd_raw_norm",
    "r_now_raw_norm",
    "qdot_ee_norm",
    "qdot_phi_norm",
    "qdot_cmd_norm",
    "rd_frozen",
    "d_ht_x",
    "d_ht_y",
    "d_ht_z",
    "human_delta_phi",
    "baseline_reset",
    "phi_now",
    "qdot_null_j0",
    "qdot_null_j1",
    "qdot_null_j2",
    "qdot_null_j3",
    "qdot_null_j4",
    "qdot_null_j5",
    "qdot_null_j6",
]


class ArmAngleDebugMonitor(Node):
    def __init__(self, topic, rate):
        super().__init__("arm_angle_debug_monitor")
        self.latest = None
        self.topic = topic
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(Float64MultiArray, topic, self._callback, qos)
        self.create_timer(1.0 / max(rate, 0.1), self._print_latest)
        self.get_logger().info(f"Monitoring {topic} at {rate:.1f} Hz")

    def _callback(self, msg):
        self.latest = list(msg.data)

    def _print_latest(self):
        if self.latest is None:
            return
        values = self.latest + [0.0] * max(0, len(LABELS) - len(self.latest))
        pairs = []
        for label, value in zip(LABELS, values):
            pairs.append(f"{label}={value:+.4f}")
        print(" | ".join(pairs), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm", choices=["left", "right"], default="right")
    parser.add_argument("--rate", type=float, default=2.0)
    args = parser.parse_args()

    topic = f"/cartesian_position_controller/{args.arm}_arm_angle_debug"
    rclpy.init()
    node = ArmAngleDebugMonitor(topic, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
