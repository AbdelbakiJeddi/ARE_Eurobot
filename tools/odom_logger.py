#!/usr/bin/env python3
"""Logs (x, y, yaw) from an odometry topic."""

import argparse
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class OdomLogger(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("odom_logger")
        self.create_subscription(Odometry, topic, self._cb, qos_profile_sensor_data)
        self.get_logger().info(f"Logging poses from {topic}")

    def _cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.get_logger().info(
            f"x={p.x:.3f} m, y={p.y:.3f} m, yaw={math.degrees(yaw):.1f} deg",
            throttle_duration_sec=0.5,
        )


def main() -> None:
    parser = argparse.ArgumentParser(description="Log ROS 2 odometry poses.")
    parser.add_argument("--topic", default="/odom", help="Odometry topic (default: /odom)")
    args = parser.parse_args()

    rclpy.init()
    node = OdomLogger(args.topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
