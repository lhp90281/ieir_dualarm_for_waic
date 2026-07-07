#!/usr/bin/env python3
"""Publish a waist planar target for joint1/joint2 IK testing."""

import argparse
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node


class WaistPlanarTargetPublisher(Node):
    def __init__(self, args):
        super().__init__("waist_planar_target")
        self.args = args
        self.pub = self.create_publisher(PointStamped, args.topic, 10)

    def publish_once(self):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.args.frame_id
        msg.point.x = self.args.x
        msg.point.y = 0.0
        msg.point.z = self.args.z
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, required=True, help="Target x in base_footprint frame")
    parser.add_argument("--z", type=float, required=True, help="Target z in base_footprint frame")
    parser.add_argument("--topic", default="/waist_controller/planar_target")
    parser.add_argument("--frame-id", default="base_footprint")
    parser.add_argument(
        "--duration", type=float, default=0.5,
        help="Seconds to keep publishing the target; 0 publishes once")
    parser.add_argument("--rate", type=float, default=20.0)
    args = parser.parse_args()

    rclpy.init()
    node = WaistPlanarTargetPublisher(args)
    try:
        # Give ROS discovery a brief moment so one-shot invocations are not flaky.
        end_time = time.monotonic() + max(0.0, args.duration)
        period = 1.0 / max(args.rate, 1.0)
        while rclpy.ok():
            node.publish_once()
            rclpy.spin_once(node, timeout_sec=0.0)
            if args.duration <= 0.0 or time.monotonic() >= end_time:
                break
            time.sleep(period)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
