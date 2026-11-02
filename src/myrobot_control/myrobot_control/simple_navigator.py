#!/usr/bin/env python3
"""
Simple Navigator — Stage 6: NavigateToPose Action Server.

States:
  IDLE      → waiting for an action goal
  NEED_POSE → wait until /odometry/filtered has produced a pose
  ALIGN     → rotate in place to face target point bearing
  DRIVE     → drive toward target with acceleration-limited speed + heading PID
  ORIENT    → spin to final target heading
  DONE      → stopped, goal completed

Pose from /odometry/filtered (EKF), cmd_vel to /myrobot_controller/cmd_vel (TwistStamped).
"""

import math
import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from myrobot_interfaces.action import NavigateToPose


class _IntegralState:
    def __init__(self):
        self.value = 0.0

    def reset(self):
        self.value = 0.0


class _State(Enum):
    IDLE = auto()
    NEED_POSE = auto()
    ALIGN = auto()
    DRIVE = auto()
    ORIENT = auto()


class Navigator(Node):
    def __init__(self):
        super().__init__('simple_navigator')
        self._callback_group = ReentrantCallbackGroup()

        # ── Standalone / Legacy params ───────────────────────────────────
        self.declare_parameter("standalone_mode", False)
        self.declare_parameter("wp_x", 0.0)             # target point [m]
        self.declare_parameter("wp_y", 0.0)
        self.declare_parameter("wp_yaw", 0.0)           # final heading [rad]

        # ── Rotate params ────────────────────────────────────────────────
        self.declare_parameter("kp_rotate", 1.5)
        self.declare_parameter("ki_rotate", 0.2)        # kills gyro-bias drift
        self.declare_parameter("kd_rotate", 0.4)        # damps from yaw_rate
        self.declare_parameter("w_max", 3.0)
        self.declare_parameter("min_w_rotate", 0.15)    # ramp floor near tol
        self.declare_parameter("min_overshoot_rate", 0.08)  # floor only when stalled
        self.declare_parameter("align_tol", 0.02)       # rad
        self.declare_parameter("ang_vel_thresh", 0.05)  # rad/s, "settled"

        # ── Drive params ─────────────────────────────────────────────────
        self.declare_parameter("v_max", 0.3)            # cruise speed [m/s]
        self.declare_parameter("a_max", 0.2)            # accel/decel [m/s²]
        self.declare_parameter("pos_tol", 0.02)         # m, "arrived"
        self.declare_parameter("lin_thresh", 0.03)      # m/s, "settled"
        self.declare_parameter("kp_drive", 1.5)
        self.declare_parameter("ki_drive", 0.1)
        self.declare_parameter("kd_drive", 0.4)
        self.declare_parameter("integral_max", 0.5)     # rad·s clamp (windup)
        self.declare_parameter("realign_threshold", 0.35)  # rad, re-ALIGN while driving

        # ── Safety params ────────────────────────────────────────────────
        self.declare_parameter("odom_timeout", 0.5)     # s (synced with yaml)
        self.declare_parameter("max_state_time", 10.0)  # s, rotate-state timeout
        self.declare_parameter("progress_timeout", 10.0)  # s without drive progress
        self.declare_parameter("progress_epsilon", 0.01)  # m required progress
        self.declare_parameter("rate_hz", 20.0)

        self.standalone_mode = bool(self.get_parameter("standalone_mode").value)
        self.wp_x_ = float(self.get_parameter("wp_x").value)
        self.wp_y_ = float(self.get_parameter("wp_y").value)
        self.wp_yaw_ = float(self.get_parameter("wp_yaw").value)

        self.kp_rot_ = float(self.get_parameter("kp_rotate").value)
        self.ki_rot_ = float(self.get_parameter("ki_rotate").value)
        self.kd_rot_ = float(self.get_parameter("kd_rotate").value)
        self.w_max_ = float(self.get_parameter("w_max").value)
        self.min_w_ = float(self.get_parameter("min_w_rotate").value)
        self.min_ovr_ = float(self.get_parameter("min_overshoot_rate").value)
        self.align_tol_ = float(self.get_parameter("align_tol").value)
        self.ang_thresh_ = float(self.get_parameter("ang_vel_thresh").value)

        self.v_max_ = float(self.get_parameter("v_max").value)
        self.a_max_ = float(self.get_parameter("a_max").value)
        self.pos_tol_ = float(self.get_parameter("pos_tol").value)
        self.lin_thresh_ = float(self.get_parameter("lin_thresh").value)
        self.kp_drv_ = float(self.get_parameter("kp_drive").value)
        self.ki_drv_ = float(self.get_parameter("ki_drive").value)
        self.kd_drv_ = float(self.get_parameter("kd_drive").value)
        self.int_max_ = float(self.get_parameter("integral_max").value)
        self.realign_thr_ = float(self.get_parameter("realign_threshold").value)

        self.odom_timeout_ = float(self.get_parameter("odom_timeout").value)
        self.max_state_time_ = float(self.get_parameter("max_state_time").value)
        self.progress_timeout_ = float(self.get_parameter("progress_timeout").value)
        self.progress_epsilon_ = float(self.get_parameter("progress_epsilon").value)
        self.rate_hz_ = float(self.get_parameter("rate_hz").value)
        self.dt_ = 1.0 / self.rate_hz_

        # Precomputed constants
        self._two_a_ = 2.0 * self.a_max_
        self._int_gate_ = self.align_tol_ * 25.0

        # ROS publishers and subscribers
        self._odom_sub = self.create_subscription(
            Odometry, "/odometry/filtered", self._odom_cb, qos_profile_sensor_data,
            callback_group=self._callback_group)
        self._cmd_pub = self.create_publisher(
            TwistStamped, "/myrobot_controller/cmd_vel", 10)

        # Odometry snapshot
        self._pose_ready = False
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.lin_vel = 0.0
        self._last_odom_time = self.get_clock().now()

        # Motion & state bookkeeping
        self._state = _State.IDLE
        self._state_entry = self.get_clock().now()
        self._profile_speed_ = 0.0
        self._last_drive_distance_ = 0.0
        self._last_progress_time = self.get_clock().now()
        self._current_bearing = 0.0

        # Integral accumulators
        self._rot_state = _IntegralState()
        self._drv_state = _IntegralState()

        # Action Server
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self._execute_goal,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group
        )

        self.get_logger().info('Simple Navigator Action Server ready on /navigate_to_pose.')

        # Standalone mode trigger if requested
        if self.standalone_mode:
            self.get_logger().info(
                f'Running in STANDALONE mode for waypoint=({self.wp_x_:.2f}, {self.wp_y_:.2f}) '
                f'yaw={math.degrees(self.wp_yaw_):.1f}°.')
            self._standalone_timer = self.create_timer(1.0, self._trigger_standalone)

    def _trigger_standalone(self):
        self._standalone_timer.cancel()
        self._run_mission(self.wp_x_, self.wp_y_, self.wp_yaw_, None)

    # ── ROS Callbacks ───────────────────────────────────────────────────
    def _odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
        self.yaw_rate = msg.twist.twist.angular.z
        self.lin_vel = msg.twist.twist.linear.x
        self._last_odom_time = self.get_clock().now()
        self._pose_ready = True

    def _goal_callback(self, goal_request):
        self.get_logger().info(
            f"Received goal request: x={goal_request.target_pose.x:.2f}, "
            f"y={goal_request.target_pose.y:.2f}, "
            f"theta={math.degrees(goal_request.target_pose.theta):.1f}°"
        )
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        self.get_logger().warn("Action cancel requested by client.")
        return CancelResponse.ACCEPT

    # ── Action Execution ────────────────────────────────────────────────
    def _execute_goal(self, goal_handle):
        target_x = float(goal_handle.request.target_pose.x)
        target_y = float(goal_handle.request.target_pose.y)
        target_yaw = float(goal_handle.request.target_pose.theta)
        return self._run_mission(target_x, target_y, target_yaw, goal_handle)

    def _run_mission(self, target_x: float, target_y: float, target_yaw: float, goal_handle):
        result = NavigateToPose.Result()

        # 1. Gate on odometry readiness
        while rclpy.ok() and not self._pose_ready:
            if goal_handle and goal_handle.is_cancel_requested:
                self._stop()
                goal_handle.canceled()
                result.success = False
                result.message = "Canceled while waiting for odometry"
                return result
            self.get_logger().info("Waiting for odometry...", throttle_duration_sec=2.0)
            time.sleep(0.1)

        # 2. Enter ALIGN phase
        now = self.get_clock().now()
        self._enter_align(now, target_x, target_y)
        feedback = NavigateToPose.Feedback()

        while rclpy.ok():
            # Check for cancellation
            if goal_handle and goal_handle.is_cancel_requested:
                self._stop()
                self._state = _State.IDLE
                goal_handle.canceled()
                result.success = False
                result.message = "Goal canceled"
                return result

            now = self.get_clock().now()

            # Watchdog 1: Odometry staleness
            odom_age = (now - self._last_odom_time).nanoseconds / 1e9
            if odom_age > self.odom_timeout_:
                self._stop()
                self._state = _State.IDLE
                msg = f"Odometry stale ({odom_age:.2f}s > {self.odom_timeout_}s). Aborting."
                self.get_logger().error(msg)
                if goal_handle:
                    goal_handle.abort()
                result.success = False
                result.message = msg
                return result

            # Watchdog 2: Timeout for ALIGN or ORIENT
            if (self._state in (_State.ALIGN, _State.ORIENT)
                    and (now - self._state_entry).nanoseconds / 1e9 > self.max_state_time_):
                self._stop()
                self._state = _State.IDLE
                msg = f"State {self._state.name} timed out after {self.max_state_time_}s. Aborting."
                self.get_logger().error(msg)
                if goal_handle:
                    goal_handle.abort()
                result.success = False
                result.message = msg
                return result

            # FSM execution
            dx = target_x - self.x
            dy = target_y - self.y
            to_go = math.hypot(dx, dy)

            if self._state is _State.ALIGN:
                err = self.normalize(self._bearing(target_x, target_y) - self.yaw)
                w = self.steer_pid(err, self.yaw_rate, (self.kp_rot_, self.ki_rot_, self.kd_rot_),
                                   self._rot_state, use_floor=True)
                settled = abs(err) < self.align_tol_ and abs(self.yaw_rate) < self.ang_thresh_
                if settled:
                    self.get_logger().info(
                        f"Align settled: err={math.degrees(err):.2f}°, "
                        f"yaw_rate={self.yaw_rate:.3f} rad/s. Yaw={math.degrees(self.yaw):.1f}°.")
                    self._stop()
                    self._enter_drive(now, to_go, target_x, target_y)
                else:
                    self._publish_cmd(0.0, w)

            elif self._state is _State.DRIVE:
                # Freeze bearing update near goal to avoid singularity flip
                if to_go > 3.0 * self.pos_tol_:
                    self._current_bearing = math.atan2(dy, dx)
                bearing = self._current_bearing
                heading_err = self.normalize(bearing - self.yaw)

                # Re-align if heading error exceeds threshold while not near goal
                if to_go > 3.0 * self.pos_tol_ and abs(heading_err) > self.realign_thr_:
                    self.get_logger().warn(
                        f"Heading err {math.degrees(heading_err):.1f}° > "
                        f"{math.degrees(self.realign_thr_):.1f}° — re-aligning.")
                    self._stop()
                    self._enter_align(now, target_x, target_y)
                else:
                    w = self.steer_pid(heading_err, self.yaw_rate,
                                       (self.kp_drv_, self.ki_drv_, self.kd_drv_),
                                       self._drv_state, use_floor=False)
                    v = self._profile(to_go)

                    # Progress watchdog
                    if to_go < self._last_drive_distance_ - self.progress_epsilon_:
                        self._last_drive_distance_ = to_go
                        self._last_progress_time = now
                    elif (
                        to_go > self.pos_tol_
                        and self._profile_speed_ > self.lin_thresh_
                        and (now - self._last_progress_time).nanoseconds / 1e9 > self.progress_timeout_
                    ):
                        self._stop()
                        self._state = _State.IDLE
                        msg = f"No drive progress for {self.progress_timeout_:.1f}s. Aborting."
                        self.get_logger().error(msg)
                        if goal_handle:
                            goal_handle.abort()
                        result.success = False
                        result.message = msg
                        return result

                    settled = to_go < self.pos_tol_ and abs(self.lin_vel) < self.lin_thresh_
                    if settled:
                        self.get_logger().info(
                            f"Arrived at point: to_go={to_go:.3f} m, speed={self.lin_vel:.3f} m/s.")
                        self._stop()
                        self._enter_orient(now, target_yaw)
                    else:
                        self._publish_cmd(v, w)

            elif self._state is _State.ORIENT:
                err = self.normalize(target_yaw - self.yaw)
                w = self.steer_pid(err, self.yaw_rate, (self.kp_rot_, self.ki_rot_, self.kd_rot_),
                                   self._rot_state, use_floor=True)
                settled = abs(err) < self.align_tol_ and abs(self.yaw_rate) < self.ang_thresh_
                if settled:
                    self.get_logger().info(
                        f"Orient settled: err={math.degrees(err):.2f}°, final yaw={math.degrees(self.yaw):.1f}°.")
                    self._stop()
                    self._state = _State.IDLE
                    if goal_handle:
                        goal_handle.succeed()
                    result.success = True
                    result.message = "Target pose reached successfully"
                    return result
                else:
                    self._publish_cmd(0.0, w)

            # Publish live feedback
            if goal_handle:
                feedback.distance_remaining = float(to_go)
                feedback.heading_error = float(self.normalize(self._bearing(target_x, target_y) - self.yaw))
                feedback.current_state = str(self._state.name)
                goal_handle.publish_feedback(feedback)

            time.sleep(self.dt_)

        return result

    # ── State Transitions ───────────────────────────────────────────────
    def _enter_align(self, now, tx, ty):
        self._state = _State.ALIGN
        self._state_entry = now
        self._rot_state.reset()
        bearing = self._bearing(tx, ty)
        self._current_bearing = bearing
        self.get_logger().info(
            f"→ ALIGN to ({tx:.2f}, {ty:.2f}) bearing={math.degrees(bearing):.1f}°.")

    def _enter_drive(self, now, to_go, tx, ty):
        self._state = _State.DRIVE
        self._state_entry = now
        self._drv_state.reset()
        self._profile_speed_ = 0.0
        self._last_drive_distance_ = to_go
        self._last_progress_time = now
        self._current_bearing = self._bearing(tx, ty)
        self.get_logger().info(f"→ DRIVE, to_go={to_go:.2f} m.")

    def _enter_orient(self, now, target_yaw):
        self._state = _State.ORIENT
        self._state_entry = now
        self._rot_state.reset()
        self.get_logger().info(f"→ ORIENT to {math.degrees(target_yaw):.1f}°.")

    # ── Geometry & Profile Helpers ──────────────────────────────────────
    def _bearing(self, tx: float, ty: float) -> float:
        return math.atan2(ty - self.y, tx - self.x)

    def _profile(self, to_go: float) -> float:
        """Ramp command toward a braking-distance speed envelope."""
        braking_speed = math.sqrt(self._two_a_ * max(to_go, 0.0))
        target_speed = min(self.v_max_, braking_speed)
        step = self.a_max_ * self.dt_

        if target_speed > self._profile_speed_:
            self._profile_speed_ = min(target_speed, self._profile_speed_ + step)
        else:
            self._profile_speed_ = max(target_speed, self._profile_speed_ - step)

        return self._profile_speed_

    def steer_pid(self, err: float, yaw_rate: float, gains, istate: _IntegralState,
                  use_floor: bool) -> float:
        """PID on heading error, damped from odom gyro rate."""
        kp, ki, kd = gains

        w_unclamped = kp * err + ki * istate.value - kd * yaw_rate
        saturated = abs(w_unclamped) >= self.w_max_
        if not saturated and abs(err) <= self._int_gate_:
            istate.value += err * self.dt_
        istate.value = self._clamp(istate.value, self.int_max_)

        w = self._clamp(kp * err + ki * istate.value - kd * yaw_rate, self.w_max_)

        if use_floor and abs(err) > self.align_tol_ and abs(yaw_rate) < self.min_ovr_:
            min_w = self.min_w_ * min(abs(err) / (3.0 * self.align_tol_), 1.0)
            w = math.copysign(max(abs(w), min_w), w)

        return math.copysign(min(abs(w), self.w_max_), w)

    def _publish_cmd(self, v: float, w: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def _stop(self) -> None:
        self._publish_cmd(0.0, 0.0)

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    @staticmethod
    def normalize(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = Navigator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()