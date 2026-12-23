#!/usr/bin/env python3
"""Interactive navigation tuning console for navigator_node."""

import math
import time

from geometry_msgs.msg import Pose2D
from myrobot_interfaces.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def _angle_diff(target: float, current: float) -> float:
    return math.atan2(math.sin(target - current), math.cos(target - current))


class NavTuner(Node):
    def __init__(self) -> None:
        super().__init__("nav_tuner")
        self.action_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.param_client = self.create_client(
            SetParameters, "/navigator_node/set_parameters"
        )
        self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.ready = False

    def _on_odom(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z
        self.ready = True

    def wait_ready(self) -> None:
        self.get_logger().info("Waiting for /navigate_to_pose and /odom...")
        self.action_client.wait_for_server()
        self.param_client.wait_for_service(timeout_sec=5.0)
        while rclpy.ok() and not self.ready:
            rclpy.spin_once(self, timeout_sec=0.1)

    def set_param(self, name: str, value: float) -> None:
        req = SetParameters.Request()
        req.parameters.append(
            Parameter(
                name=name,
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)
                ),
            )
        )
        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        res = future.result()
        if res and res.results[0].successful:
            print(f"Updated {name} = {value}")
        else:
            print(f"Failed to update {name}")

    def run_rotate_test(self, angle_deg: float) -> None:
        target_yaw = _angle_diff(self.yaw + math.radians(angle_deg), 0.0)
        goal = NavigateToPose.Goal()
        goal.target_pose = Pose2D(x=self.x, y=self.y, theta=target_yaw)

        t0 = time.monotonic()
        peak_w = 0.0
        send_fut = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh.accepted:
            print("Goal rejected.")
            return

        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            peak_w = max(peak_w, abs(self.w))
            err = math.degrees(_angle_diff(target_yaw, self.yaw))
            print(f"\rErr: {err:+.2f} deg | w: {self.w:+.2f} rad/s", end="", flush=True)

        elapsed = time.monotonic() - t0
        final_err = math.degrees(_angle_diff(target_yaw, self.yaw))
        print(f"\nDone in {elapsed:.2f}s | Final err: {final_err:+.2f} deg | Peak w: {peak_w:.2f} rad/s")

    def run_drive_test(self, distance_m: float) -> None:
        sx, sy, syaw = self.x, self.y, self.yaw
        tx = sx + distance_m * math.cos(syaw)
        ty = sy + distance_m * math.sin(syaw)
        goal = NavigateToPose.Goal()
        goal.target_pose = Pose2D(x=tx, y=ty, theta=syaw)

        t0 = time.monotonic()
        peak_v = 0.0
        send_fut = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh.accepted:
            print("Goal rejected.")
            return

        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            peak_v = max(peak_v, abs(self.v))
            to_go = math.hypot(tx - self.x, ty - self.y)
            print(f"\rTo go: {to_go:.3f} m | v: {self.v:.2f} m/s", end="", flush=True)

        elapsed = time.monotonic() - t0
        travelled = math.hypot(self.x - sx, self.y - sy)
        print(f"\nDone in {elapsed:.2f}s | Travelled: {travelled:.3f} m | Peak v: {peak_v:.2f} m/s")


def main() -> None:
    rclpy.init()
    tuner = NavTuner()
    tuner.wait_ready()
    try:
        while rclpy.ok():
            print("\n[1] In-Place Rotation Test")
            print("[2] Straight Drive Test")
            print("[3] Tune Turn Params")
            print("[4] Tune Drive/Profiler/Creep Params")
            print("[q] Quit")
            choice = input("Select: ").strip().lower()
            if choice == "1":
                ang = input("Angle deg [90]: ").strip()
                tuner.run_rotate_test(float(ang) if ang else 90.0)
            elif choice == "2":
                dist = input("Distance m [1.0]: ").strip()
                tuner.run_drive_test(float(dist) if dist else 1.0)
            elif choice == "3":
                for p in ["kp_turn", "min_w_turn", "w_max", "align_tol"]:
                    val = input(f"{p} (blank=skip): ").strip()
                    if val:
                        tuner.set_param(p, float(val))
            elif choice == "4":
                for p in ["kp_drive", "kd_drive", "v_max", "a_max", "pos_tol", "realign_threshold", "creep_speed"]:
                    val = input(f"{p} (blank=skip): ").strip()
                    if val:
                        tuner.set_param(p, float(val))
            elif choice == "q":
                break
    except KeyboardInterrupt:
        pass
    finally:
        tuner.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
