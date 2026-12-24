#!/usr/bin/env python3
"""Sequential YAML mission runner driving /navigate_to_pose."""

import math
import threading

from geometry_msgs.msg import Pose2D
from myrobot_interfaces.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from myrobot_control.mission import Mission, MissionStep, load_mission_file


class MissionRunnerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_runner_node")
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        self.declare_parameter("mission_file", "")
        self.declare_parameter("auto_start", False)
        self.declare_parameter("server_timeout", 20.0)

        self.mission_file = str(self.get_parameter("mission_file").value)
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.server_timeout = float(self.get_parameter("server_timeout").value)

        self._mission: Mission | None = None
        self._step_idx = 0
        self._running = False
        self._holding = False
        self._hold_timer = None
        self._active_goal_handle = None

        self._status_pub = self.create_publisher(String, "/mission/status", 10)
        self._action_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self._cb_group
        )
        self.create_service(
            Trigger, "/mission/start", self._on_start_service, callback_group=self._cb_group
        )
        self.create_service(
            Trigger, "/mission/abort", self._on_abort_service, callback_group=self._cb_group
        )

        if self.mission_file:
            try:
                self._mission = load_mission_file(self.mission_file)
                self.get_logger().info(
                    f"Loaded mission '{self._mission.name}' "
                    f"({len(self._mission.steps)} steps) from {self.mission_file}"
                )
            except Exception as exc:
                self.get_logger().error(f"Failed to load mission file: {exc}")
                self._publish_status(f"FAILED:load_error:{exc}")
        else:
            self.get_logger().warn("No mission_file parameter set — waiting for /mission/start.")
            self._publish_status("IDLE:no_mission")

        self._auto_timer = (
            self.create_timer(0.5, self._auto_start_once, callback_group=self._cb_group)
            if self.auto_start and self._mission is not None
            else None
        )

    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    def _auto_start_once(self) -> None:
        if self._auto_timer is not None:
            self._auto_timer.cancel()
            self._auto_timer = None
        self._begin_mission()

    def _on_start_service(
        self, _req: Trigger.Request, resp: Trigger.Response
    ) -> Trigger.Response:
        ok, msg = self._begin_mission()
        resp.success = ok
        resp.message = msg
        return resp

    def _on_abort_service(
        self, _req: Trigger.Request, resp: Trigger.Response
    ) -> Trigger.Response:
        msg = self._abort_mission("Mission aborted by service")
        resp.success = True
        resp.message = msg
        return resp

    def _begin_mission(self) -> tuple[bool, str]:
        with self._lock:
            if self._mission is None:
                return (False, "No valid mission loaded")
            if self._running:
                return (False, "Mission already running")
            self._cancel_hold_timer_locked()
            self._running = True
            self._step_idx = 0

        self.get_logger().info(f"Starting mission '{self._mission.name}'.")
        if not self._action_client.wait_for_server(timeout_sec=self.server_timeout):
            with self._lock:
                self._running = False
            msg = f"/navigate_to_pose unavailable after {self.server_timeout:.1f}s"
            self.get_logger().error(msg)
            self._publish_status(f"FAILED:{msg}")
            return (False, msg)

        self._dispatch_current_step()
        return (True, f"Started mission '{self._mission.name}'")

    def _abort_mission(self, reason: str) -> str:
        with self._lock:
            self._cancel_hold_timer_locked()
            gh = self._active_goal_handle
            self._active_goal_handle = None
            self._running = False
            self._holding = False

        if gh is not None:
            gh.cancel_goal_async()
        self.get_logger().warn(reason)
        self._publish_status(f"ABORTED:{reason}")
        return reason

    def _cancel_hold_timer_locked(self) -> None:
        if self._hold_timer is not None:
            self._hold_timer.cancel()
            self._hold_timer = None

    def _dispatch_current_step(self) -> None:
        with self._lock:
            if not self._running or self._mission is None:
                return
            if self._step_idx >= len(self._mission.steps):
                name = self._mission.name
                self._running = False
                self._holding = False
                self.get_logger().info(f"Mission '{name}' complete.")
                self._publish_status(f"DONE:{name}")
                return

            idx = self._step_idx
            total = len(self._mission.steps)
            step: MissionStep = self._mission.steps[idx]

        self.get_logger().info(
            f"Step [{idx + 1}/{total}] '{step.name}': "
            f"({step.x:.2f}, {step.y:.2f}, {math.degrees(step.yaw):.1f} deg)"
        )
        self._publish_status(f"RUNNING:{idx + 1}/{total}:{step.name}")

        goal = NavigateToPose.Goal()
        goal.target_pose = Pose2D(x=step.x, y=step.y, theta=step.yaw)
        future = self._action_client.send_goal_async(
            goal, feedback_callback=self._on_feedback
        )
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._abort_mission("Navigator rejected goal")
            return

        with self._lock:
            if not self._running:
                goal_handle.cancel_goal_async()
                return
            self._active_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_goal_result)

    def _on_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        self.get_logger().info(
            f"[{fb.current_state}] dist={fb.distance_remaining:.2f}m "
            f"err={math.degrees(fb.heading_error):.1f}deg",
            throttle_duration_sec=2.0,
        )

    def _on_goal_result(self, future) -> None:
        result = future.result().result
        with self._lock:
            if not self._running or self._mission is None:
                return
            self._active_goal_handle = None
            idx = self._step_idx
            total = len(self._mission.steps)
            step = self._mission.steps[idx]

        if not result.success:
            self._abort_mission(f"Step '{step.name}' failed: {result.message}")
            return

        self.get_logger().info(f"Reached [{idx + 1}/{total}] '{step.name}'.")
        if step.hold > 0.0:
            with self._lock:
                self._holding = True
                self._hold_timer = self.create_timer(
                    step.hold, self._on_hold_done, callback_group=self._cb_group
                )
            self._publish_status(f"HOLDING:{idx + 1}/{total}:{step.name}")
        else:
            with self._lock:
                self._step_idx += 1
            self._dispatch_current_step()

    def _on_hold_done(self) -> None:
        with self._lock:
            self._cancel_hold_timer_locked()
            if not self._running:
                return
            self._holding = False
            self._step_idx += 1
        self._dispatch_current_step()

    def destroy_node(self) -> bool:
        if self._running:
            self._abort_mission("Shutting down")
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MissionRunnerNode()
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
