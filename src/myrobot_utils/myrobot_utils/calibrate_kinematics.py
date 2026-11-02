#!/usr/bin/env python3
"""
Kinematics Calibration Wizard — Calibrates wheel radius and wheel separation
for diff_drive_controller (controllers.yaml).

Tests:
  1. Straight Line Test: Drives commanded distance (e.g. 2.0m). Compares odom vs
     real tape measurement to compute corrected `wheel_radius` and wheel multipliers.
  2. Spin Test: Spins in place for N full revolutions (e.g. 5x 360°). Compares odom
     vs real angular error to compute corrected `wheel_separation`.
"""

import math
import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


class KinematicsCalibrator(Node):
    def __init__(self):
        super().__init__('kinematics_calibrator')

        self.cmd_pub = self.create_publisher(
            TwistStamped, '/myrobot_controller/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/myrobot_controller/odom', self._odom_cb, qos_profile_sensor_data)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        # Baseline parameters from controllers.yaml
        self.base_wheel_radius = 0.033
        self.base_wheel_separation = 0.34

    def _odom_cb(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny, cosy)
        self.odom_received = True

    def publish_cmd(self, v: float, w: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.publish_cmd(0.0, 0.0)

    def wait_for_odom(self):
        self.get_logger().info("Waiting for /myrobot_controller/odom...")
        while rclpy.ok() and not self.odom_received:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Odometry connected.")

    def run_straight_test(self, target_dist=1.5, speed=0.25):
        """Drives straight for target_dist according to current odometry."""
        self.wait_for_odom()
        start_x = self.current_x
        start_y = self.current_y

        print(f"\n[Starting Straight Test: Target = {target_dist:.2f} m at {speed:.2f} m/s]")
        print("Position the robot on the start line. Driving in 3 seconds...")
        time.sleep(3.0)

        rate = self.create_rate(20.0)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            dist_travelled = math.hypot(self.current_x - start_x, self.current_y - start_y)
            dist_remaining = target_dist - dist_travelled

            if dist_remaining <= 0.01:
                break

            # Ramp speed down as we approach end
            cmd_v = min(speed, max(0.05, dist_remaining))
            self.publish_cmd(cmd_v, 0.0)
            print(f"\rTravelled: {dist_travelled:.3f} m / {target_dist:.2f} m", end="", flush=True)
            rate.sleep()

        self.stop()
        final_odom = math.hypot(self.current_x - start_x, self.current_y - start_y)
        print(f"\nStopped. Odom reported travel: {final_odom:.4f} m\n")

        # Interactive measurement input
        try:
            actual_str = input("Measure with tape: Enter actual distance travelled in meters (e.g. 1.485): ")
            actual_dist = float(actual_str)
        except ValueError:
            print("Invalid input. Aborting calculation.")
            return

        ratio = actual_dist / final_odom
        corrected_radius = self.base_wheel_radius * ratio

        print("\n" + "=" * 55)
        print("   WHEEL RADIUS CALIBRATION RESULTS")
        print("=" * 55)
        print(f"Odom Reported:    {final_odom:.4f} m")
        print(f"Actual Measured:  {actual_dist:.4f} m")
        print(f"Correction Ratio: {ratio:.4f}")
        print(f"Current Radius:   {self.base_wheel_radius:.4f} m")
        print(f"Corrected Radius: {corrected_radius:.5f} m")
        print("=" * 55)
        print("To update controllers.yaml:")
        print(f"  wheel_radius: {corrected_radius:.5f}")
        print("  # OR:")
        print(f"  left_wheel_radius_multiplier: {ratio:.4f}")
        print(f"  right_wheel_radius_multiplier: {ratio:.4f}")
        print("=" * 55 + "\n")

    def run_spin_test(self, num_rotations=5, spin_speed=1.5):
        """Spins in place for num_rotations full revolutions."""
        self.wait_for_odom()
        target_rad = num_rotations * 2.0 * math.pi

        print(f"\n[Starting Spin Test: {num_rotations} rotations ({math.degrees(target_rad):.0f}°) at {spin_speed:.2f} rad/s]")
        print("Mark heading on the floor. Spinning in 3 seconds...")
        time.sleep(3.0)

        accumulated_yaw = 0.0
        last_yaw = self.current_yaw

        rate = self.create_rate(20.0)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            dyaw = self.current_yaw - last_yaw
            while dyaw > math.pi:
                dyaw -= 2.0 * math.pi
            while dyaw < -math.pi:
                dyaw += 2.0 * math.pi

            accumulated_yaw += dyaw
            last_yaw = self.current_yaw

            remaining = target_rad - accumulated_yaw
            if remaining <= 0.02:
                break

            cmd_w = min(spin_speed, max(0.2, remaining))
            self.publish_cmd(0.0, cmd_w)
            deg_done = math.degrees(accumulated_yaw)
            deg_target = math.degrees(target_rad)
            print(f"\rRotated: {deg_done:.1f}° / {deg_target:.0f}°", end="", flush=True)
            rate.sleep()

        self.stop()
        odom_deg = math.degrees(accumulated_yaw)
        print(f"\nStopped. Odom reported: {odom_deg:.1f}° ({num_rotations} turns)\n")

        try:
            err_str = input(
                "Measure heading offset: How many degrees did the robot miss or overshoot the start line?\n"
                "(Positive = overshot, Negative = undershot, 0 = perfect alignment): "
            )
            offset_deg = float(err_str)
        except ValueError:
            print("Invalid input. Aborting calculation.")
            return

        actual_deg = (num_rotations * 360.0) + offset_deg
        ratio = odom_deg / actual_deg
        corrected_separation = self.base_wheel_separation * ratio

        print("\n" + "=" * 55)
        print("   WHEEL SEPARATION CALIBRATION RESULTS")
        print("=" * 55)
        print(f"Odom Reported:       {odom_deg:.1f}°")
        print(f"Actual Rotated:      {actual_deg:.1f}°")
        print(f"Correction Ratio:    {ratio:.4f}")
        print(f"Current Separation:  {self.base_wheel_separation:.4f} m")
        print(f"Corrected Separation:{corrected_separation:.5f} m")
        print("=" * 55)
        print("To update controllers.yaml:")
        print(f"  wheel_separation: {corrected_separation:.5f}")
        print("  # OR:")
        print(f"  wheel_separation_multiplier: {ratio:.4f}")
        print("=" * 55 + "\n")


def main(args=None):
    rclpy.init(args=args)
    calibrator = KinematicsCalibrator()

    try:
        while rclpy.ok():
            print("\n=======================================================")
            print("   ROS 2 Control Kinematics Calibration Wizard         ")
            print("=======================================================")
            print(" [1] Straight Line Test (Wheel Radius Calibration)     ")
            print(" [2] In-Place Spin Test (Wheel Separation Calibration) ")
            print(" [q] Quit                                              ")
            print("=======================================================")
            choice = input("Select an option [1/2/q]: ").strip().lower()

            if choice == '1':
                try:
                    d = float(input("Enter test distance in meters [default 1.5]: ") or "1.5")
                except ValueError:
                    d = 1.5
                calibrator.run_straight_test(target_dist=d)
            elif choice == '2':
                try:
                    n = int(input("Enter number of full rotations [default 5]: ") or "5")
                except ValueError:
                    n = 5
                calibrator.run_spin_test(num_rotations=n)
            elif choice == 'q':
                break
            else:
                print("Invalid selection.")
    except KeyboardInterrupt:
        pass
    finally:
        calibrator.stop()
        calibrator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
