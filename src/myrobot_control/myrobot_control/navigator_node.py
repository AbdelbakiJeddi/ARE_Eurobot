#!/usr/bin/env python3
"""Single-goal navigation action server on /navigate_to_pose."""

import math
import threading
from dataclasses import dataclass, replace

from geometry_msgs.msg import Twist
from myrobot_interfaces.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from myrobot_control.fsm import (
    NavConfig,
    NavFSM,
    NavState,
    StepStatus,
)


@dataclass
class _ActiveGoal:
    goal_handle: object
    done_event: threading.Event
    status: StepStatus = StepStatus.RUNNING
    message: str = ""


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class NavigatorNode(Node):
    def __init__(self) -> None:
        super().__init__("navigator_node")
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        self._config = self._load_config()
        self.declare_parameter("rate_hz", 20.0)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.dt = 1.0 / max(self.rate_hz, 1.0)

        self.fsm = NavFSM(self._config)
        self._active_goal: _ActiveGoal | None = None
        self._goal_limits = (0.0, 0.0)

        self._has_odom = False
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._lin_vel = 0.0
        self._yaw_rate = 0.0
        self._last_odom_ns: int | None = None

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "/navigate_to_pose",
            execute_callback=self._execute_goal,
            goal_callback=self._on_goal_request,
            cancel_callback=self._on_cancel_request,
            callback_group=self._cb_group,
        )
        self.add_on_set_parameters_callback(self._on_params_changed)
        self.create_timer(self.dt, self._tick, callback_group=self._cb_group)

        self.get_logger().info("navigator_node ready on /navigate_to_pose.")

    def _load_config(self) -> NavConfig:
        defaults = NavConfig()
        for name, field in NavConfig.__dataclass_fields__.items():
            self.declare_parameter(name, getattr(defaults, name))
        return NavConfig(**{name: self.get_parameter(name).value for name in NavConfig.__dataclass_fields__})

    def _on_params_changed(self, params) -> SetParametersResult:
        updates = {}
        for param in params:
            if param.name not in NavConfig.__dataclass_fields__:
                continue
            try:
                updates[param.name] = type(getattr(self._config, param.name))(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(successful=False, reason=f"Invalid value for {param.name}")
        with self._lock:
            self._config = replace(self._config, **updates)
            self.fsm.update_config(self._config.for_goal(*self._goal_limits))
        return SetParametersResult(successful=True)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        with self._lock:
            self._x = float(msg.pose.pose.position.x)
            self._y = float(msg.pose.pose.position.y)
            self._yaw = _yaw_from_quat(msg.pose.pose.orientation)
            self._lin_vel = float(msg.twist.twist.linear.x)
            self._yaw_rate = float(msg.twist.twist.angular.z)
            self._last_odom_ns = self.get_clock().now().nanoseconds
            self._has_odom = True

    def _on_goal_request(self, goal_request) -> GoalResponse:
        for value in (goal_request.v_max, goal_request.pos_tol):
            if not math.isfinite(value) or value < 0.0:
                self.get_logger().warn("Rejecting goal: v_max and pos_tol must be 0 or more.")
                return GoalResponse.REJECT
        with self._lock:
            if self._active_goal is not None:
                self.get_logger().warn("Rejecting goal: navigator_node is busy.")
                return GoalResponse.REJECT
        self.get_logger().info(
            f"Goal accepted: ({goal_request.target_pose.x:.2f}, "
            f"{goal_request.target_pose.y:.2f}, "
            f"{math.degrees(goal_request.target_pose.theta):.1f} deg)"
        )
        return GoalResponse.ACCEPT

    def _on_cancel_request(self, goal_handle) -> CancelResponse:
        self.get_logger().info("Cancel requested on active goal.")
        with self._lock:
            if (
                self._active_goal is not None
                and self._active_goal.goal_handle is goal_handle
            ):
                out = self.fsm.cancel()
                self._publish_cmd(0.0, 0.0)
                self._active_goal.status = out.status
                self._active_goal.message = out.message
                self._active_goal.done_event.set()
        return CancelResponse.ACCEPT

    def _execute_goal(self, goal_handle) -> NavigateToPose.Result:
        result = NavigateToPose.Result()
        active = _ActiveGoal(goal_handle=goal_handle, done_event=threading.Event())

        with self._lock:
            self._active_goal = active
            request = goal_handle.request
            target = request.target_pose
            self._goal_limits = (float(request.v_max), float(request.pos_tol))
            self.fsm.update_config(self._config.for_goal(*self._goal_limits))
            self.fsm.start(
                target_x=target.x,
                target_y=target.y,
                target_yaw=target.theta,
                now_sec=self._now_sec(),
                current_x=self._x if self._has_odom else None,
                current_y=self._y if self._has_odom else None,
                backward=bool(request.backward),
            )

        while rclpy.ok():
            if active.done_event.wait(timeout=0.05):
                break
            if goal_handle.is_cancel_requested:
                with self._lock:
                    if self._active_goal is active:
                        out = self.fsm.cancel()
                        self._publish_cmd(0.0, 0.0)
                        active.status = out.status
                        active.message = out.message
                break

        with self._lock:
            if self._active_goal is active:
                self._active_goal = None
            status = active.status
            message = active.message

        result.success = status is StepStatus.SUCCEEDED
        result.blocked = status is StepStatus.BLOCKED
        result.message = message or ("Target pose reached" if result.success else "Aborted")

        if status is StepStatus.SUCCEEDED:
            goal_handle.succeed()
        elif status is StepStatus.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()

        return result

    def _tick(self) -> None:
        with self._lock:
            active = self._active_goal
            if active is None:
                return

            if not self._has_odom or self._last_odom_ns is None:
                self._publish_cmd(0.0, 0.0)
                return

            now_ns = self.get_clock().now().nanoseconds
            now_sec = now_ns * 1e-9
            odom_age = (now_ns - self._last_odom_ns) * 1e-9

            out = self.fsm.step(
                pose_x=self._x,
                pose_y=self._y,
                pose_yaw=self._yaw,
                lin_vel=self._lin_vel,
                yaw_rate=self._yaw_rate,
                odom_age_sec=odom_age,
                now_sec=now_sec,
                dt=self.dt,
            )

            self._publish_cmd(out.v, out.w)

            if out.state is not NavState.IDLE:
                fb = NavigateToPose.Feedback()
                fb.distance_remaining = float(out.distance_remaining)
                fb.heading_error = float(out.heading_error)
                fb.current_state = out.state.name
                fb.nearly_there = out.nearly_there
                active.goal_handle.publish_feedback(fb)

            if out.status is not StepStatus.RUNNING:
                active.status = out.status
                active.message = out.message
                active.done_event.set()

    def _publish_cmd(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def destroy_node(self) -> bool:
        self._publish_cmd(0.0, 0.0)
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = NavigatorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
