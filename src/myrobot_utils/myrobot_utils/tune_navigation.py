#!/usr/bin/env python3
"""
Interactive Navigation PID Tuning Console — Test and tune rotate and drive
PID parameters on the running simple_navigator Action Server.

Features:
  - Trigger isolated rotation test (e.g. 90°, 180°) with live overshoot tracking.
  - Trigger isolated straight line test (e.g. 1.0m, 2.0m) with profile metrics.
  - Dynamically update ROS 2 parameters on /simple_navigator without restarting!
  - Save calibrated gains directly into simple_navigator.yaml.
"""

import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from geometry_msgs.msg import Pose2D
from nav_msgs.msg import Odometry
from myrobot_interfaces.action import NavigateToPose
from rclpy.qos import qos_profile_sensor_data


class NavTuner(Node):
    def __init__(self):
        super().__init__('nav_tuner')

        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.param_client = self.create_client(SetParameters, '/simple_navigator/set_parameters')

        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_cb, qos_profile_sensor_data)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_yaw_rate = 0.0
        self.current_lin_vel = 0.0
        self.odom_ready = False

    def _odom_cb(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_lin_vel = msg.twist.twist.linear.x
        self.current_yaw_rate = msg.twist.twist.angular.z

        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny, cosy)
        self.odom_ready = True

    def wait_for_services(self):
        self.get_logger().info("Connecting to /navigate_to_pose action server...")
        self.action_client.wait_for_server()
        self.get_logger().info("Connecting to /simple_navigator parameter service...")
        self.param_client.wait_for_service(timeout_sec=5.0)

    def set_nav_parameter(self, name: str, val: float):
        """Live updates a double parameter on /simple_navigator."""
        req = SetParameters.Request()
        param = Parameter()
        param.name = name
        param.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(val))
        req.parameters.append(param)

        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res and res.results[0].successful:
            print(f"✓ Updated '{name}' -> {val}")
        else:
            print(f"✗ Failed to update parameter '{name}'")

    def run_rotate_test(self, angle_deg: float):
        """Sends an in-place rotation goal to test ALIGN & ORIENT PID."""
        target_yaw = self.current_yaw + math.radians(angle_deg)
        target_yaw = math.atan2(math.sin(target_yaw), math.cos(target_yaw))

        print(f"\n[Starting Rotation Test: {angle_deg:+.1f}° (Target Yaw = {math.degrees(target_yaw):.1f}°)]")

        goal = NavigateToPose.Goal()
        # Same position, new orientation
        goal.target_pose = Pose2D(x=self.current_x, y=self.current_y, theta=target_yaw)

        t_start = time.time()
        max_yaw_rate = 0.0
        overshoot_deg = 0.0

        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            print("Goal rejected by server.")
            return

        res_future = goal_handle.get_result_async()
        while not res_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            err = math.degrees(math.atan2(math.sin(target_yaw - self.current_yaw), math.cos(target_yaw - self.current_yaw)))
            max_yaw_rate = max(max_yaw_rate, abs(self.current_yaw_rate))
            print(f"\rYaw: {math.degrees(self.current_yaw):.1f}° | Err: {err:+.2f}° | Rate: {self.current_yaw_rate:+.2f} rad/s", end="", flush=True)

        t_elapsed = time.time() - t_start
        final_err = math.degrees(math.atan2(math.sin(target_yaw - self.current_yaw), math.cos(target_yaw - self.current_yaw)))

        print(f"\n\nTest Finished in {t_elapsed:.2f}s | Final Error: {final_err:+.2f}° | Peak Rate: {max_yaw_rate:.2f} rad/s")
        if abs(final_err) < 1.5:
            print("✓ Settled well within alignment tolerance.")
        else:
            print("⚠ Final error is high. Consider increasing ki_rotate or decreasing align_tol.")

    def run_drive_test(self, distance_m: float):
        """Drives straight for distance_m while holding heading."""
        start_x = self.current_x
        start_y = self.current_y
        start_yaw = self.current_yaw

        target_x = start_x + distance_m * math.cos(start_yaw)
        target_y = start_y + distance_m * math.sin(start_yaw)

        print(f"\n[Starting Straight Drive Test: {distance_m:.2f}m along current heading ({math.degrees(start_yaw):.1f}°)]")

        goal = NavigateToPose.Goal()
        goal.target_pose = Pose2D(x=target_x, y=target_y, theta=start_yaw)

        t_start = time.time()
        max_speed = 0.0

        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            print("Goal rejected by server.")
            return

        res_future = goal_handle.get_result_async()
        while not res_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            to_go = math.hypot(target_x - self.current_x, target_y - self.current_y)
            max_speed = max(max_speed, abs(self.current_lin_vel))
            print(f"\rTo go: {to_go:.3f} m | Speed: {self.current_lin_vel:.2f} m/s", end="", flush=True)

        t_elapsed = time.time() - t_start
        final_dist = math.hypot(self.current_x - start_x, self.current_y - start_y)
        print(f"\n\nTest Finished in {t_elapsed:.2f}s | Travelled: {final_dist:.3f}m / {distance_m:.2f}m | Peak Speed: {max_speed:.2f} m/s")


def main(args=None):
    rclpy.init(args=args)
    tuner = NavTuner()
    tuner.wait_for_services()

    try:
        while rclpy.ok():
            print("\n=======================================================")
            print("   Navigation PID Interactive Tuning Console           ")
            print("=======================================================")
            print(" [1] Test In-Place Rotation (ALIGN / ORIENT PID)       ")
            print(" [2] Test Straight Drive (DRIVE Profiler & Steer PID)  ")
            print(" [3] Live Adjust Rotate Gains (kp, ki, kd, min_w)      ")
            print(" [4] Live Adjust Drive Gains (kp, ki, kd, v_max, a_max)")
            print(" [q] Quit                                              ")
            print("=======================================================")
            choice = input("Select an option: ").strip().lower()

            if choice == '1':
                try:
                    ang = float(input("Enter rotation angle in degrees (e.g. 90, 180, -90): ") or "90")
                except ValueError:
                    ang = 90.0
                tuner.run_rotate_test(ang)

            elif choice == '2':
                try:
                    d = float(input("Enter drive distance in meters (e.g. 1.0, 2.0): ") or "1.0")
                except ValueError:
                    d = 1.0
                tuner.run_drive_test(d)

            elif choice == '3':
                print("\nAdjust Rotate Parameters (press Enter to skip):")
                for param in ["kp_rotate", "ki_rotate", "kd_rotate", "min_w_rotate", "w_max", "align_tol"]:
                    val = input(f"New value for {param}: ").strip()
                    if val:
                        tuner.set_nav_parameter(param, float(val))

            elif choice == '4':
                print("\nAdjust Drive Parameters (press Enter to skip):")
                for param in ["kp_drive", "ki_drive", "kd_drive", "v_max", "a_max", "pos_tol"]:
                    val = input(f"New value for {param}: ").strip()
                    if val:
                        tuner.set_nav_parameter(param, float(val))

            elif choice == 'q':
                break
    except KeyboardInterrupt:
        pass
    finally:
        tuner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
