#!/usr/bin/env python3
"""Calibrates wheel_radius and wheel_separation against tape measurements."""

import argparse
import math
import pathlib
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import yaml

ROBOT_YAML = pathlib.Path(__file__).resolve().parents[1] / "src/myrobot_bringup/config/robot.yaml"


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class KinematicsCalibrator(Node):
    def __init__(self, wheel_radius: float, wheel_separation: float) -> None:
        super().__init__("kinematics_calibrator")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.odom_sub = self.create_subscription(
            Odometry, "/wheel/odom", self._odom_cb, qos_profile_sensor_data
        )

        self.wheel_radius = wheel_radius
        self.wheel_separation = wheel_separation
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False

    def _odom_cb(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self.odom_received = True

    def publish_cmd(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def stop(self) -> None:
        self.publish_cmd(0.0, 0.0)

    def wait_for_odom(self) -> None:
        self.get_logger().info("Waiting for /wheel/odom...")
        while rclpy.ok() and not self.odom_received:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Wheel odometry connected.")

    def run_straight_test(self, target_dist: float = 1.5, speed: float = 0.25) -> None:
        self.wait_for_odom()
        start_x, start_y = self.x, self.y

        print(f"\n[Straight Test: {target_dist:.2f} m at {speed:.2f} m/s]")
        print("Align robot on start tape. Driving in 3 seconds...")
        time.sleep(3.0)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            travelled = math.hypot(self.x - start_x, self.y - start_y)
            remaining = target_dist - travelled
            if remaining <= 0.01:
                break
            self.publish_cmd(min(speed, max(0.05, remaining)), 0.0)
            print(f"\rTravelled: {travelled:.3f} / {target_dist:.2f} m", end="", flush=True)
            time.sleep(0.02)

        self.stop()
        final_odom = math.hypot(self.x - start_x, self.y - start_y)
        print(f"\nStopped. /wheel/odom reported: {final_odom:.4f} m")

        try:
            actual_dist = float(input("Enter tape-measured distance [m]: "))
        except ValueError:
            print("Invalid input.")
            return

        ratio = actual_dist / max(final_odom, 1e-6)
        corrected_radius = self.wheel_radius * ratio

        print("\n" + "=" * 55)
        print(f"Odom reported:     {final_odom:.4f} m")
        print(f"Actual measured:   {actual_dist:.4f} m (ratio {ratio:.4f})")
        print(f"Update config/robot.yaml -> base_node:")
        print(f"  wheel_radius: {corrected_radius:.5f}")
        print("=" * 55)

    def run_spin_test(self, num_rotations: int = 5, spin_speed: float = 1.5) -> None:
        self.wait_for_odom()
        target_rad = num_rotations * 2.0 * math.pi

        print(f"\n[Spin Test: {num_rotations} full turns at {spin_speed:.2f} rad/s]")
        print("Mark floor heading. Spinning in 3 seconds...")
        time.sleep(3.0)

        accumulated = 0.0
        last_yaw = self.yaw

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            dyaw = math.atan2(math.sin(self.yaw - last_yaw), math.cos(self.yaw - last_yaw))
            accumulated += dyaw
            last_yaw = self.yaw

            remaining = target_rad - accumulated
            if remaining <= 0.02:
                break
            self.publish_cmd(0.0, min(spin_speed, max(0.2, remaining)))
            print(
                f"\rRotated: {math.degrees(accumulated):.1f} / {math.degrees(target_rad):.0f} deg",
                end="",
                flush=True,
            )
            time.sleep(0.02)

        self.stop()
        odom_deg = math.degrees(accumulated)
        print(f"\nStopped. /wheel/odom reported: {odom_deg:.1f} deg")

        try:
            offset_deg = float(
                input("Heading offset in deg (+ overshot, - undershot, 0 exact): ")
            )
        except ValueError:
            print("Invalid input.")
            return

        actual_deg = num_rotations * 360.0 + offset_deg
        ratio = odom_deg / max(actual_deg, 1e-6)
        corrected_sep = self.wheel_separation * ratio

        print("\n" + "=" * 55)
        print(f"Odom reported:      {odom_deg:.1f} deg")
        print(f"Actual rotated:     {actual_deg:.1f} deg (ratio {ratio:.4f})")
        print(f"Update config/robot.yaml -> base_node:")
        print(f"  wheel_separation: {corrected_sep:.5f}")
        print("=" * 55)


def main() -> None:
    current = yaml.safe_load(ROBOT_YAML.read_text(encoding="utf-8"))["base_node"]["ros__parameters"]
    parser = argparse.ArgumentParser(
        description="Calibrate wheel radius and separation.",
        epilog="The corrections scale the values base_node runs with (default: config/robot.yaml).",
    )
    parser.add_argument("--wheel-radius", type=float, default=current["wheel_radius"])
    parser.add_argument("--wheel-separation", type=float, default=current["wheel_separation"])
    args = parser.parse_args()

    rclpy.init()
    node = KinematicsCalibrator(args.wheel_radius, args.wheel_separation)
    try:
        while rclpy.ok():
            print("\n[1] Straight Line Test (wheel_radius)")
            print("[2] In-Place Spin Test (wheel_separation)")
            print("[q] Quit")
            choice = input("Select [1/2/q]: ").strip().lower()
            if choice == "1":
                d = input("Distance in m [1.5]: ").strip()
                node.run_straight_test(target_dist=float(d) if d else 1.5)
            elif choice == "2":
                n = input("Full rotations [5]: ").strip()
                node.run_spin_test(num_rotations=int(n) if n else 5)
            elif choice == "q":
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
