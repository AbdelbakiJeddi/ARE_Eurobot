#!/usr/bin/env python3
"""
Simple Navigator v2 — Multi-Waypoint Engine with Arena Localization & Live Control.

Engineered for Eurobot competition:
  - Multi-waypoint mission execution (queue of waypoints).
  - Smooth Fly-by transitions vs. Precision Stop & Orient.
  - Bidirectional driving support (shortest-turn reverse motion).
  - Initial Pose / Arena frame offset (aligns odom with table starting zone).
  - Interactive mission commands: START, PAUSE, RESUME, CANCEL, SKIP, ESTOP.
  - Real-time telemetry status, planned path & driven trajectory publishing.
  - Dynamic parameter tuning callback (tuner updates gains without restart).
  - Preserves proven PID steering, anti-windup, and trapezoidal velocity profiler.
"""

import json
import math
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import List, Optional
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String

try:
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from myrobot_interfaces.action import NavigateToPose
    ACTION_SERVER_AVAILABLE = True
except ImportError:
    ACTION_SERVER_AVAILABLE = False


@dataclass
class Waypoint:
    x: float                     # Arena X [m]
    y: float                     # Arena Y [m]
    yaw: Optional[float] = None  # Desired heading [rad] at arrival (None = keep bearing)
    v_max: Optional[float] = None # Speed limit override for this leg [m/s]
    stop: bool = True            # True = stop & orient; False = flyby without stopping
    wait_time: float = 0.0       # Dwell time after arrival [s]
    reverse: bool = False        # Force reverse drive to target


class _IntegralState:
    def __init__(self):
        self.value = 0.0

    def reset(self):
        self.value = 0.0


class _State(Enum):
    NEED_POSE = auto()
    IDLE = auto()
    ALIGN = auto()
    DRIVE = auto()
    ORIENT = auto()
    WAIT_TASK = auto()
    PAUSED = auto()
    DONE = auto()


class Navigator(Node):
    def __init__(self):
        super().__init__('simple_navigator')

        # ── Waypoint / Mission Parameters ────────────────────────────────────
        self.declare_parameter("wp_x", 0.0)
        self.declare_parameter("wp_y", 0.0)
        self.declare_parameter("wp_yaw", 0.0)
        self.declare_parameter("flyby_radius", 0.08)       # [m] transition radius for flyby waypoints
        self.declare_parameter("allow_reverse", True)      # choose reverse if target is behind

        # ── Rotate (ALIGN & ORIENT) Parameters ──────────────────────────────
        self.declare_parameter("kp_rotate", 1.5)
        self.declare_parameter("ki_rotate", 0.2)
        self.declare_parameter("kd_rotate", 0.4)
        self.declare_parameter("w_max", 3.0)
        self.declare_parameter("min_w_rotate", 0.15)
        self.declare_parameter("min_overshoot_rate", 0.08)
        self.declare_parameter("align_tol", 0.02)          # [rad] (~1.1 deg)
        self.declare_parameter("ang_vel_thresh", 0.05)     # [rad/s]

        # ── Drive Parameters ────────────────────────────────────────────────
        self.declare_parameter("v_max", 0.3)               # [m/s]
        self.declare_parameter("a_max", 0.2)               # [m/s²]
        self.declare_parameter("pos_tol", 0.02)            # [m] arrived tolerance
        self.declare_parameter("lin_thresh", 0.03)         # [m/s] settled velocity
        self.declare_parameter("kp_drive", 1.5)
        self.declare_parameter("ki_drive", 0.1)
        self.declare_parameter("kd_drive", 0.4)
        self.declare_parameter("integral_max", 0.5)
        self.declare_parameter("realign_threshold", 0.35)  # [rad] re-align if drifted

        # ── Safety & Loop Parameters ─────────────────────────────────────────
        self.declare_parameter("odom_timeout", 1.0)        # [s]
        self.declare_parameter("max_state_time", 15.0)     # [s]
        self.declare_parameter("progress_timeout", 10.0)   # [s]
        self.declare_parameter("progress_epsilon", 0.01)   # [m]
        self.declare_parameter("rate_hz", 20.0)

        # Cache parameter values
        self._load_parameters()
        self.add_on_set_parameters_callback(self._on_parameters_changed)

        self.dt_ = 1.0 / self.rate_hz_
        self._two_a_ = 2.0 * self.a_max_
        self._int_gate_ = self.align_tol_ * 25.0

        # ── Arena Localization Offsets (Map / Table Frame) ───────────────────
        # When robot boots, odom is (0,0,0). Initial pose sets arena frame offset.
        self._arena_offset_x = 0.0
        self._arena_offset_y = 0.0
        self._arena_offset_yaw = 0.0

        # Current Robot Pose in Arena Frame
        self.arena_x = 0.0
        self.arena_y = 0.0
        self.arena_yaw = 0.0
        self.raw_odom_x = 0.0
        self.raw_odom_y = 0.0
        self.raw_odom_yaw = 0.0
        self.yaw_rate = 0.0
        self.lin_vel = 0.0
        self._pose_ready = False
        self._last_odom_time = self.get_clock().now()

        # ── Mission Queue ────────────────────────────────────────────────────
        self._waypoints: List[Waypoint] = []
        self._current_wp_idx = 0
        self._is_driving_reverse = False

        # Load initial parameter waypoint if specified
        init_wp_x = float(self.get_parameter("wp_x").value)
        init_wp_y = float(self.get_parameter("wp_y").value)
        init_wp_yaw = float(self.get_parameter("wp_yaw").value)
        if abs(init_wp_x) > 1e-4 or abs(init_wp_y) > 1e-4:
            self._waypoints.append(Waypoint(x=init_wp_x, y=init_wp_y, yaw=init_wp_yaw, stop=True))

        # Drive & PID states
        self._profile_speed_ = 0.0
        self._last_drive_distance_ = 0.0
        self._last_progress_time = self.get_clock().now()
        self._task_wait_start = self.get_clock().now()
        self._rot_state = _IntegralState()
        self._drv_state = _IntegralState()

        # FSM state
        self._state = _State.NEED_POSE
        self._prev_state_before_pause = _State.IDLE
        self._state_entry = self.get_clock().now()

        # Driven path history (for UI visualization)
        self._driven_path_msg = Path()
        self._driven_path_msg.header.frame_id = "map"
        self._last_path_record_pos = (0.0, 0.0)

        # ── ROS 2 Pubs, Subs, Timers ─────────────────────────────────────────
        self._odom_sub = self.create_subscription(
            Odometry, "/odometry/filtered", self._odom_cb, qos_profile_sensor_data)

        self._cmd_pub = self.create_publisher(
            TwistStamped, "/myrobot_controller/cmd_vel", 10)

        # Initial pose listener (from Web Studio or RViz 2D Pose Estimate)
        self._initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self._initial_pose_cb, 10)
        self._initial_pose_simple_sub = self.create_subscription(
            PoseStamped, "/simple_nav/set_initial_pose", self._initial_pose_simple_cb, 10)

        # Mission & Command interfaces
        self._mission_sub = self.create_subscription(
            String, "/simple_nav/set_mission", self._set_mission_cb, 10)
        self._cmd_sub = self.create_subscription(
            String, "/simple_nav/cmd", self._cmd_cb, 10)

        # Telemetry & Visualization publishers
        self._status_pub = self.create_publisher(String, "/simple_nav/status", 10)
        self._planned_path_pub = self.create_publisher(Path, "/simple_nav/planned_path", 10)
        self._driven_path_pub = self.create_publisher(Path, "/simple_nav/driven_path", 10)

        # Status publishing timer (10 Hz)
        self._telemetry_timer = self.create_timer(0.1, self._publish_telemetry)

        # Action Server setup
        self._action_server = None
        self._action_goal_handle = None
        if ACTION_SERVER_AVAILABLE:
            self._action_server = ActionServer(
                self,
                NavigateToPose,
                'navigate_to_pose',
                execute_callback=self._execute_action_cb,
                goal_callback=self._goal_action_cb,
                cancel_callback=self._cancel_action_cb,
            )
            self.get_logger().info("Action Server /navigate_to_pose online.")

        self.get_logger().info("Simple Navigator v2 ready (Multi-Waypoint, Action Server & Web Studio compatible).")

    # ── Parameter Management ─────────────────────────────────────────────────
    def _load_parameters(self):
        self.flyby_radius_ = float(self.get_parameter("flyby_radius").value)
        self.allow_reverse_ = bool(self.get_parameter("allow_reverse").value)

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

    def _on_parameters_changed(self, params):
        for param in params:
            name = param.name
            val = param.value
            if name == "v_max": self.v_max_ = float(val)
            elif name == "a_max":
                self.a_max_ = float(val)
                self._two_a_ = 2.0 * self.a_max_
            elif name == "kp_rotate": self.kp_rot_ = float(val)
            elif name == "ki_rotate": self.ki_rot_ = float(val)
            elif name == "kd_rotate": self.kd_rot_ = float(val)
            elif name == "kp_drive": self.kp_drv_ = float(val)
            elif name == "ki_drive": self.ki_drv_ = float(val)
            elif name == "kd_drive": self.kd_drv_ = float(val)
            elif name == "pos_tol": self.pos_tol_ = float(val)
            elif name == "align_tol":
                self.align_tol_ = float(val)
                self._int_gate_ = self.align_tol_ * 25.0
            elif name == "flyby_radius": self.flyby_radius_ = float(val)
            self.get_logger().info(f"Dynamic param update: {name} = {val}")
        return SetParametersResult(successful=True)

    # ── Arena Localization & Coordinate Transformation ───────────────────────
    def _set_initial_arena_pose(self, x: float, y: float, yaw: float):
        """Align internal arena frame so current robot pose matches specified (x, y, yaw)."""
        self._arena_offset_yaw = self.normalize(yaw - self.raw_odom_yaw)
        cos_off = math.cos(self._arena_offset_yaw)
        sin_off = math.sin(self._arena_offset_yaw)

        self._arena_offset_x = x - (self.raw_odom_x * cos_off - self.raw_odom_y * sin_off)
        self._arena_offset_y = y - (self.raw_odom_x * sin_off + self.raw_odom_y * cos_off)

        # Clear driven path history
        self._driven_path_msg.poses.clear()
        self._last_path_record_pos = (x, y)

        self.get_logger().info(
            f"Initial Arena Pose set: X={x:.3f}m, Y={y:.3f}m, Yaw={math.degrees(yaw):.1f}°"
        )
        self._update_arena_pose()

    def _update_arena_pose(self):
        cos_off = math.cos(self._arena_offset_yaw)
        sin_off = math.sin(self._arena_offset_yaw)
        self.arena_x = self._arena_offset_x + (self.raw_odom_x * cos_off - self.raw_odom_y * sin_off)
        self.arena_y = self._arena_offset_y + (self.raw_odom_x * sin_off + self.raw_odom_y * cos_off)
        self.arena_yaw = self.normalize(self.raw_odom_yaw + self._arena_offset_yaw)

    def _initial_pose_cb(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
        self._set_initial_arena_pose(x, y, yaw)

    def _initial_pose_simple_cb(self, msg: PoseStamped):
        x = msg.pose.position.x
        y = msg.pose.position.y
        yaw = self._yaw_from_quaternion(msg.pose.orientation)
        self._set_initial_arena_pose(x, y, yaw)

    # ── ROS Callbacks: Odometry & Commands ───────────────────────────────────
    def _odom_cb(self, msg: Odometry):
        self.raw_odom_x = msg.pose.pose.position.x
        self.raw_odom_y = msg.pose.pose.position.y
        self.raw_odom_yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
        self.yaw_rate = msg.twist.twist.angular.z
        self.lin_vel = msg.twist.twist.linear.x
        self._last_odom_time = self.get_clock().now()
        self._pose_ready = True
        self._update_arena_pose()

        # Accumulate driven path breadcrumbs every 3 cm of travel
        dist_moved = math.hypot(self.arena_x - self._last_path_record_pos[0],
                                self.arena_y - self._last_path_record_pos[1])
        if dist_moved >= 0.03:
            p = PoseStamped()
            p.header.stamp = msg.header.stamp
            p.header.frame_id = "map"
            p.pose.position.x = self.arena_x
            p.pose.position.y = self.arena_y
            self._driven_path_msg.poses.append(p)
            self._last_path_record_pos = (self.arena_x, self.arena_y)
            # Limit history to 2000 points
            if len(self._driven_path_msg.poses) > 2000:
                self._driven_path_msg.poses.pop(0)
            self._driven_path_pub.publish(self._driven_path_msg)

    def _set_mission_cb(self, msg: String):
        """Receive mission JSON: [{'x': 1.2, 'y': 0.8, 'yaw': 0.0, 'stop': True, 'wait_time': 1.0}, ...]"""
        try:
            data = json.loads(msg.data)
            new_wps: List[Waypoint] = []
            for item in data:
                wp = Waypoint(
                    x=float(item['x']),
                    y=float(item['y']),
                    yaw=float(item['yaw']) if 'yaw' in item and item['yaw'] is not None else None,
                    v_max=float(item['v_max']) if 'v_max' in item and item['v_max'] is not None else None,
                    stop=bool(item.get('stop', True)),
                    wait_time=float(item.get('wait_time', 0.0)),
                    reverse=bool(item.get('reverse', False))
                )
                new_wps.append(wp)

            self._waypoints = new_wps
            self._current_wp_idx = 0
            self._publish_planned_path()
            self.get_logger().info(f"Loaded mission with {len(self._waypoints)} waypoints.")
            # Automatically start mission if pose is ready
            if self._pose_ready:
                self._enter_align(self.get_clock().now())
        except Exception as e:
            self.get_logger().error(f"Failed to parse mission JSON: {e}")

    def _cmd_cb(self, msg: String):
        cmd = msg.data.strip().upper()
        now = self.get_clock().now()
        if cmd == "START":
            if self._waypoints:
                self._current_wp_idx = 0
                self._enter_align(now)
        elif cmd == "PAUSE":
            if self._state not in (_State.PAUSED, _State.IDLE, _State.DONE):
                self._prev_state_before_pause = self._state
                self._state = _State.PAUSED
                self._stop()
                self.get_logger().info("Mission PAUSED.")
        elif cmd == "RESUME":
            if self._state is _State.PAUSED:
                self._state = self._prev_state_before_pause
                self._state_entry = now
                self.get_logger().info(f"Mission RESUMED to state {self._state.name}.")
        elif cmd in ("CANCEL", "ESTOP"):
            self._stop()
            self._state = _State.IDLE
            self._waypoints.clear()
            self.get_logger().warn("Mission CANCELLED / E-STOP.")
        elif cmd == "SKIP":
            self._advance_waypoint(now)
            self.get_logger().info("Skipped to next waypoint.")

    # ── Action Server Callbacks (NavigateToPose) ─────────────────────────────
    def _goal_action_cb(self, goal_request):
        self.get_logger().info("Action Server: Goal request accepted.")
        return GoalResponse.ACCEPT

    def _cancel_action_cb(self, goal_handle):
        self.get_logger().info("Action Server: Cancel request received.")
        self._stop()
        self._state = _State.IDLE
        return CancelResponse.ACCEPT

    async def _execute_action_cb(self, goal_handle):
        self.get_logger().info("Action Server: Executing NavigateToPose goal...")
        self._action_goal_handle = goal_handle
        req = goal_handle.request

        gx = req.pose.pose.position.x
        gy = req.pose.pose.position.y
        q = req.pose.pose.orientation
        gyaw = self._yaw_from_quaternion(q)

        v_max = float(req.v_max) if req.v_max > 0.05 else None
        pos_tol = float(req.pos_tol) if req.pos_tol > 0.005 else self.pos_tol_
        reverse = bool(req.reverse)

        # Configure single waypoint goal
        self._waypoints = [Waypoint(x=gx, y=gy, yaw=gyaw, v_max=v_max, stop=True, reverse=reverse)]
        self._current_wp_idx = 0
        self._publish_planned_path()

        if self._pose_ready:
            self._enter_align(self.get_clock().now())

        # Wait until FSM reaches DONE or IDLE (cancelled/aborted)
        while rclpy.ok() and self._state not in (_State.DONE, _State.IDLE):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self._stop()
                self._state = _State.IDLE
                self._action_goal_handle = None
                res = NavigateToPose.Result()
                res.success = False
                res.message = "Navigation goal cancelled."
                return res
            time.sleep(0.05)

        res = NavigateToPose.Result()
        if self._state is _State.DONE:
            goal_handle.succeed()
            res.success = True
            res.message = "Goal reached successfully."
            res.final_pose.header.frame_id = "map"
            res.final_pose.pose.position.x = self.arena_x
            res.final_pose.pose.position.y = self.arena_y
        else:
            goal_handle.abort()
            res.success = False
            res.message = f"Aborted in state {self._state.name}."

        self._action_goal_handle = None
        return res

    # ── Main FSM Control Loop ────────────────────────────────────────────────
    def _control_cb(self):
        if self._state in (_State.IDLE, _State.DONE, _State.PAUSED):
            return

        now = self.get_clock().now()

        if self._state is _State.NEED_POSE:
            if not self._pose_ready:
                self.get_logger().info("Waiting for odometry...", throttle_duration_sec=2.0)
                return
            if self._waypoints:
                self._enter_align(now)
            else:
                self._state = _State.IDLE
            return

        # Watchdogs
        odom_age = (now - self._last_odom_time).nanoseconds / 1e9
        if odom_age > self.odom_timeout_:
            self.get_logger().error(f"Odometry stale ({odom_age:.2f}s > {self.odom_timeout_}s). Stopping.")
            self._stop()
            self._state = _State.IDLE
            return

        state_duration = (now - self._state_entry).nanoseconds / 1e9
        if self._state in (_State.ALIGN, _State.ORIENT) and state_duration > self.max_state_time_:
            self.get_logger().error(f"State {self._state.name} timed out after {self.max_state_time_}s. Aborting.")
            self._stop()
            self._state = _State.IDLE
            return

        if self._state is _State.ALIGN:
            self._align()
        elif self._state is _State.DRIVE:
            self._drive()
        elif self._state is _State.ORIENT:
            self._orient()
        elif self._state is _State.WAIT_TASK:
            self._wait_task()

    # ── FSM State Actions ────────────────────────────────────────────────────
    @property
    def current_target(self) -> Optional[Waypoint]:
        if 0 <= self._current_wp_idx < len(self._waypoints):
            return self._waypoints[self._current_wp_idx]
        return None

    def _bearing(self) -> float:
        wp = self.current_target
        if not wp: return 0.0
        return math.atan2(wp.y - self.arena_y, wp.x - self.arena_x)

    def _to_go(self) -> float:
        wp = self.current_target
        if not wp: return 0.0
        return math.hypot(wp.x - self.arena_x, wp.y - self.arena_y)

    def _enter_align(self, now):
        wp = self.current_target
        if not wp:
            self._state = _State.DONE
            self._stop()
            return

        self._state = _State.ALIGN
        self._state_entry = now
        self._rot_state.reset()

        # Decide whether to drive forward or in reverse
        direct_bearing = self._bearing()
        heading_err = self.normalize(direct_bearing - self.arena_yaw)

        if wp.reverse or (self.allow_reverse_ and abs(heading_err) > (math.pi * 0.65)):
            self._is_driving_reverse = True
        else:
            self._is_driving_reverse = False

        target_heading = self.normalize(direct_bearing + math.pi) if self._is_driving_reverse else direct_bearing
        self.get_logger().info(
            f"→ ALIGN WP[{self._current_wp_idx+1}/{len(self._waypoints)}] to ({wp.x:.2f}, {wp.y:.2f}) "
            f"heading={math.degrees(target_heading):.1f}° (Reverse={self._is_driving_reverse})"
        )

    def _enter_drive(self, now):
        self._state = _State.DRIVE
        self._state_entry = now
        self._drv_state.reset()
        self._profile_speed_ = 0.0
        self._last_drive_distance_ = self._to_go()
        self._last_progress_time = now
        self.get_logger().info(f"→ DRIVE, to_go={self._to_go():.2f}m.")

    def _enter_orient(self, now):
        wp = self.current_target
        if not wp or wp.yaw is None:
            # No specific yaw requested, check for wait time or next waypoint
            self._handle_arrival(now)
            return

        self._state = _State.ORIENT
        self._state_entry = now
        self._rot_state.reset()
        self.get_logger().info(f"→ ORIENT to {math.degrees(wp.yaw):.1f}°.")

    def _enter_wait_task(self, now, duration: float):
        self._state = _State.WAIT_TASK
        self._state_entry = now
        self._task_wait_start = now
        self._stop()
        self.get_logger().info(f"→ WAIT_TASK for {duration:.1f}s.")

    # ── ALIGN Execution ──────────────────────────────────────────────────────
    def _align(self):
        direct_bearing = self._bearing()
        desired_heading = self.normalize(direct_bearing + math.pi) if self._is_driving_reverse else direct_bearing
        err = self.normalize(desired_heading - self.arena_yaw)

        w = self.steer_pid(err, self.yaw_rate, (self.kp_rot_, self.ki_rot_, self.kd_rot_),
                           self._rot_state, use_floor=True)

        settled = abs(err) < self.align_tol_ and abs(self.yaw_rate) < self.ang_thresh_
        if settled:
            self._stop()
            self._enter_drive(self.get_clock().now())
            return

        self._publish_cmd(0.0, w)

    # ── DRIVE Execution ──────────────────────────────────────────────────────
    def _drive(self):
        wp = self.current_target
        if not wp:
            self._stop()
            self._state = _State.DONE
            return

        to_go = self._to_go()
        direct_bearing = self._bearing()
        desired_heading = self.normalize(direct_bearing + math.pi) if self._is_driving_reverse else direct_bearing
        heading_err = self.normalize(desired_heading - self.arena_yaw)

        # Re-alignment check if robot gets severely bumped off heading
        if abs(heading_err) > self.realign_thr_:
            self.get_logger().warn(f"Heading drift {math.degrees(heading_err):.1f}° > threshold — re-aligning.")
            self._stop()
            self._enter_align(self.get_clock().now())
            return

        # Heading correction PID
        w = self.steer_pid(heading_err, self.yaw_rate,
                           (self.kp_drv_, self.ki_drv_, self.kd_drv_),
                           self._drv_state, use_floor=False)

        # Velocity profiling
        effective_vmax = wp.v_max if wp.v_max is not None else self.v_max_

        # Smooth Flyby condition: If intermediate waypoint and stop is False
        has_next = (self._current_wp_idx + 1) < len(self._waypoints)
        if not wp.stop and has_next:
            if to_go <= self.flyby_radius_:
                self.get_logger().info(f"Fly-by reached WP[{self._current_wp_idx+1}] (dist={to_go:.3f}m) — Advancing.")
                self._current_wp_idx += 1
                self._enter_align(self.get_clock().now())
                return
            # Maintain cruising speed through flyby
            v_target = effective_vmax
        else:
            # Precision stop trapezoid
            braking_speed = math.sqrt(self._two_a_ * max(to_go, 0.0))
            v_target = min(effective_vmax, braking_speed)

        # Ramp profile speed
        step = self.a_max_ * self.dt_
        if v_target > self._profile_speed_:
            self._profile_speed_ = min(v_target, self._profile_speed_ + step)
        else:
            self._profile_speed_ = max(v_target, self._profile_speed_ - step)

        cmd_v = -self._profile_speed_ if self._is_driving_reverse else self._profile_speed_

        # Progress watchdog
        now = self.get_clock().now()
        if to_go < self._last_drive_distance_ - self.progress_epsilon_:
            self._last_drive_distance_ = to_go
            self._last_progress_time = now
        elif (to_go > self.pos_tol_ and self._profile_speed_ > self.lin_thresh_
              and (now - self._last_progress_time).nanoseconds / 1e9 > self.progress_timeout_):
            self.get_logger().error(f"No drive progress for {self.progress_timeout_:.1f}s. Stopping.")
            self._stop()
            self._state = _State.IDLE
            return

        # Arrival settling check (for precision stop)
        settled = to_go < self.pos_tol_ and abs(self.lin_vel) < self.lin_thresh_
        if settled:
            self._stop()
            self._enter_orient(now)
            return

        self._publish_cmd(cmd_v, w)

    # ── ORIENT Execution ────────────────────────────────────────────────────
    def _orient(self):
        wp = self.current_target
        if not wp or wp.yaw is None:
            self._handle_arrival(self.get_clock().now())
            return

        err = self.normalize(wp.yaw - self.arena_yaw)
        w = self.steer_pid(err, self.yaw_rate, (self.kp_rot_, self.ki_rot_, self.kd_rot_),
                           self._rot_state, use_floor=True)

        settled = abs(err) < self.align_tol_ and abs(self.yaw_rate) < self.ang_thresh_
        if settled:
            self._stop()
            self._handle_arrival(self.get_clock().now())
            return

        self._publish_cmd(0.0, w)

    # ── Task Wait Execution ─────────────────────────────────────────────────
    def _wait_task(self):
        now = self.get_clock().now()
        wp = self.current_target
        wait_dur = wp.wait_time if wp else 0.0
        elapsed = (now - self._task_wait_start).nanoseconds / 1e9
        if elapsed >= wait_dur:
            self._advance_waypoint(now)

    def _handle_arrival(self, now):
        wp = self.current_target
        if wp and wp.wait_time > 0.05:
            self._enter_wait_task(now, wp.wait_time)
        else:
            self._advance_waypoint(now)

    def _advance_waypoint(self, now):
        self._current_wp_idx += 1
        if self._current_wp_idx < len(self._waypoints):
            self._enter_align(now)
        else:
            self._state = _State.DONE
            self._stop()
            self.get_logger().info("Mission COMPLETE. All waypoints achieved.")

    # ── Steering PID Helper ──────────────────────────────────────────────────
    def steer_pid(self, err: float, yaw_rate: float, gains, istate: _IntegralState,
                  use_floor: bool) -> float:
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

    # ── Telemetry & Path Publishing ──────────────────────────────────────────
    def _publish_telemetry(self):
        to_go = self._to_go()
        direct_bearing = self._bearing()
        desired_heading = self.normalize(direct_bearing + math.pi) if self._is_driving_reverse else direct_bearing
        heading_err = self.normalize(desired_heading - self.arena_yaw)

        status_dict = {
            "state": self._state.name,
            "wp_index": self._current_wp_idx + 1 if self._waypoints else 0,
            "total_wps": len(self._waypoints),
            "pose": {
                "x": round(self.arena_x, 4),
                "y": round(self.arena_y, 4),
                "yaw_deg": round(math.degrees(self.arena_yaw), 1)
            },
            "velocity": {
                "linear": round(self.lin_vel, 3),
                "angular": round(self.yaw_rate, 3)
            },
            "metrics": {
                "distance_to_go": round(to_go, 3),
                "heading_err_deg": round(math.degrees(heading_err), 1),
                "reverse": self._is_driving_reverse
            }
        }
        msg = String()
        msg.data = json.dumps(status_dict)
        self._status_pub.publish(msg)

        # Publish Action Feedback if an action goal is executing
        if ACTION_SERVER_AVAILABLE and self._action_goal_handle and self._action_goal_handle.is_active:
            fb = NavigateToPose.Feedback()
            fb.current_pose.header.frame_id = "map"
            fb.current_pose.pose.position.x = self.arena_x
            fb.current_pose.pose.position.y = self.arena_y
            fb.distance_to_goal = float(to_go)
            fb.heading_error = float(heading_err)
            fb.state = self._state.name
            self._action_goal_handle.publish_feedback(fb)

    def _publish_planned_path(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = "map"

        # Start with current position
        p0 = PoseStamped()
        p0.header = path.header
        p0.pose.position.x = self.arena_x
        p0.pose.position.y = self.arena_y
        path.poses.append(p0)

        for wp in self._waypoints:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x = wp.x
            p.pose.position.y = wp.y
            path.poses.append(p)

        self._planned_path_pub.publish(path)

    # ── Command & Utility Helpers ────────────────────────────────────────────
    def _publish_cmd(self, v: float, w: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def _stop(self):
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
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()