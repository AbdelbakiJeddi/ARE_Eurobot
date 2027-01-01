#!/usr/bin/env python3
"""Sequential YAML mission runner driving /navigate_to_pose."""

from functools import partial
import math
import threading

from geometry_msgs.msg import Pose2D
from myrobot_interfaces.action import NavigateToPose
from myrobot_interfaces.srv import MeasureWall, ResetPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

from myrobot_control.approach import ApproachConfig, SkipWall, line_up, touch
from myrobot_control.match_start import MatchStart
from myrobot_control.mission import Mission, MissionStep, load_mission_file

APPROACH_WALL = "APPROACH_WALL"
STAND_STILL = 0.3
MEASURE_TIMEOUT = 4.0
ODOM_TIMEOUT = 0.5
BLOCKED_WAIT = 1.0
BLOCKED_RETRIES = 3
POSITION_WAIT = 0.2
CORD_PERIOD = 0.02
TEAMS = ("yellow", "blue")


class MissionRunnerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_runner_node")
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        self.declare_parameter("mission_file", "")
        self.declare_parameter("cord_start", False)
        self.declare_parameter("cord_pin", 17)
        self.declare_parameter("team", "")
        for team in TEAMS:
            self.declare_parameter(f"mission_{team}", "")
        self.declare_parameter("server_timeout", 20.0)

        self.server_timeout = float(self.get_parameter("server_timeout").value)

        self._mission: Mission | None = None
        self._step_idx = 0
        self._running = False
        self._holding = False
        self._hold_timer = None
        self._active_goal_handle = None
        self._run = 0
        self._wall_missing = False
        self._nearly_there = False
        self._measure_timer = None
        self._pose = None
        self._pose_ns = 0

        defaults = ApproachConfig()
        self._approach = ApproachConfig(**{
            name: float(self.declare_parameter(name, getattr(defaults, name)).value)
            for name in ApproachConfig.__dataclass_fields__
        })

        self._status_pub = self.create_publisher(String, "/mission/status", 10)
        self._action_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self._cb_group
        )
        self._wall_client = self.create_client(
            MeasureWall, "/vision/measure_wall", callback_group=self._cb_group
        )
        self._pose_client = self.create_client(
            ResetPose, "/localization/reset_pose", callback_group=self._cb_group
        )
        self._measure_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data, callback_group=self._cb_group
        )
        self.create_service(
            Trigger, "/mission/start", self._on_start_service, callback_group=self._cb_group
        )
        self.create_service(
            Trigger, "/mission/abort", self._on_abort_service, callback_group=self._cb_group
        )

        if self.get_parameter("cord_start").value:
            self._wait_for_cord()
        elif self.get_parameter("mission_file").value:
            self._load_mission()
        else:
            self.get_logger().warn("No mission_file parameter set — waiting for /mission/start.")
            self._publish_status("IDLE:no_mission")

    def _load_mission(self) -> None:
        path = str(self.get_parameter("mission_file").value)
        self._mission = None
        try:
            self._mission = load_mission_file(path)
            self.get_logger().info(
                f"Loaded mission '{self._mission.name}' "
                f"({len(self._mission.steps)} steps) from {path}"
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to load mission file: {exc}")
            self._publish_status(f"FAILED:load_error:{exc}")

    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)

    def _wait_for_cord(self) -> None:
        try:
            from gpiozero import Button

            self._cord = Button(int(self.get_parameter("cord_pin").value), pull_up=True)
        except Exception as exc:
            self.get_logger().error(f"Cannot read the start cord: {exc}")
            self._publish_status(f"FAILED:cord: {exc}")
            return
        self._match_start = MatchStart()
        self._start_status = ""
        self._gyro = False
        self._team = ""
        self._chosen: Mission | None = None
        self._choice_problem = ""
        self.create_subscription(
            Imu, "/imu/data_raw", self._on_imu, qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self.create_timer(
            CORD_PERIOD, self._check_start, callback_group=MutuallyExclusiveCallbackGroup()
        )

    def _on_imu(self, _msg: Imu) -> None:
        self._gyro = True

    def _check_start(self) -> None:
        if self._running:
            self._match_start.reset()
            return
        self._choose()
        status, go = self._match_start.step(
            self.get_clock().now().nanoseconds * 1e-9,
            self._missing(),
            self._gyro,
            f"{self._team}:{self._chosen.name}" if self._chosen else "",
            self._cord.is_pressed,
        )
        if go:
            self._start_status = ""
            self._begin_mission(self._chosen)
        elif status != self._start_status:
            self._start_status = status
            self.get_logger().info(status)
            self._publish_status(status)

    def _missing(self) -> str:
        if not self._action_client.server_is_ready():
            return "navigator"
        if not self._pose_client.service_is_ready():
            return "localization"
        if not self._has_position():
            return "encoders"
        return self._choice_problem

    def _choose(self) -> None:
        team = str(self.get_parameter("team").value)
        if team == self._team:
            return
        self._team, self._chosen, self._choice_problem = team, None, ""
        if not team:
            return
        try:
            if team not in TEAMS:
                raise ValueError("choose yellow or blue")
            mission = load_mission_file(str(self.get_parameter(f"mission_{team}").value))
            if mission.team != team:
                raise ValueError(f"this file is for {mission.team}")
            if mission.start is None:
                raise ValueError("the file has no start position")
            self._chosen = mission
        except Exception as exc:
            self._choice_problem = f"mission {team}: {exc}"

    def _has_position(self) -> bool:
        age = (self.get_clock().now().nanoseconds - self._pose_ns) * 1e-9
        return self._pose is not None and age <= ODOM_TIMEOUT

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

    def _begin_mission(self, chosen: Mission | None = None) -> tuple[bool, str]:
        with self._lock:
            if self._running:
                return (False, "Mission already running")
            if not self._has_position():
                return (False, "No position: the encoders are not sending")
            if chosen is None:
                self._load_mission()
            else:
                self._mission = chosen
            if self._mission is None:
                return (False, "No valid mission loaded")
            self._cancel_hold_timer_locked()
            self._running = True
            self._run += 1
            self._step_idx = 0
            self._wall_missing = False

        self.get_logger().info(f"Starting mission '{self._mission.name}'.")
        if not self._action_client.wait_for_server(timeout_sec=self.server_timeout):
            with self._lock:
                self._running = False
            msg = f"/navigate_to_pose unavailable after {self.server_timeout:.1f}s"
            self.get_logger().error(msg)
            self._publish_status(f"FAILED:{msg}")
            return (False, msg)

        if self._mission.start is None:
            self._dispatch_current_step()
        elif not self._set_start(*self._mission.start):
            msg = "localization_node does not take the start position"
            self._abort_mission(msg)
            return (False, msg)
        return (True, f"Started mission '{self._mission.name}'")

    def _set_start(self, x: float, y: float, yaw: float) -> bool:
        if not self._pose_client.wait_for_service(timeout_sec=self.server_timeout):
            return False
        run = self._run

        def placed(future) -> None:
            if run != self._run:
                return
            if future.result().success:
                self._after(POSITION_WAIT, self._dispatch_current_step)
            else:
                self._abort_mission("Start position refused")

        request = ResetPose.Request(x=x, y=y, yaw=yaw)
        self._pose_client.call_async(request).add_done_callback(placed)
        return True

    def _abort_mission(self, reason: str) -> str:
        with self._lock:
            self._cancel_hold_timer_locked()
            self._cancel_measure_timer_locked()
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

    def _cancel_measure_timer_locked(self) -> None:
        if self._measure_timer is not None:
            self._measure_timer.cancel()
            self._measure_timer = None

    def _on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (p.x, p.y, yaw)
        self._pose_ns = self.get_clock().now().nanoseconds

    def _dispatch_current_step(self) -> None:
        with self._lock:
            if not self._running or self._mission is None:
                return
            skipped = []
            while self._wall_missing and self._step_idx < len(self._mission.steps):
                step = self._mission.steps[self._step_idx]
                if step.task is None or step.task == APPROACH_WALL:
                    break
                skipped.append(step.name)
                self._step_idx += 1
            if skipped:
                self.get_logger().warn(f"No stones, skipping: {', '.join(skipped)}")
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

        if step.task not in (None, APPROACH_WALL):
            self.get_logger().warn(f"Task '{step.task}' is not implemented: only driving there.")
        self._drive_to(
            step.x, step.y, step.yaw, self._on_waypoint_reached, step.speed,
            backward=step.backward,
        )

    def _drive_to(
        self,
        x: float,
        y: float,
        yaw: float,
        then,
        v_max: float = 0.0,
        pos_tol: float = 0.0,
        backward: bool = False,
    ) -> None:
        goal = NavigateToPose.Goal()
        goal.target_pose = Pose2D(x=x, y=y, theta=yaw)
        goal.v_max = v_max
        goal.pos_tol = pos_tol
        goal.backward = backward
        self._send_goal(goal, then, BLOCKED_RETRIES)

    def _send_goal(self, goal, then, retries: int) -> None:
        with self._lock:
            if not self._running:
                return
            run = self._run
            self._nearly_there = False
        future = self._action_client.send_goal_async(
            goal, feedback_callback=partial(self._on_feedback, run)
        )
        future.add_done_callback(partial(self._on_goal_response, run, goal, then, retries))

    def _on_goal_response(self, run: int, goal, then, retries: int, future) -> None:
        goal_handle = future.result()
        with self._lock:
            current = self._running and run == self._run
            if current and goal_handle.accepted:
                self._active_goal_handle = goal_handle
        if not goal_handle.accepted:
            if current:
                self._abort_mission("Navigator rejected goal")
            return
        if not current:
            goal_handle.cancel_goal_async()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(partial(self._on_goal_result, run, goal, then, retries))

    def _on_feedback(self, run: int, feedback_msg) -> None:
        fb = feedback_msg.feedback
        with self._lock:
            arriving = (
                fb.nearly_there and not self._nearly_there and self._running and run == self._run
            )
            if arriving:
                self._nearly_there = True
                name = self._mission.steps[self._step_idx].name
        if arriving:
            self._publish_status(f"NEARLY_THERE:{name}")
        self.get_logger().info(
            f"[{fb.current_state}] dist={fb.distance_remaining:.2f}m "
            f"err={math.degrees(fb.heading_error):.1f}deg",
            throttle_duration_sec=2.0,
        )

    def _on_goal_result(self, run: int, goal, then, retries: int, future) -> None:
        result = future.result().result
        with self._lock:
            if not self._running or run != self._run:
                return
            self._active_goal_handle = None
            step = self._mission.steps[self._step_idx]

        if result.blocked and retries > 0:
            self._after(BLOCKED_WAIT, partial(self._send_goal, goal, then, retries - 1))
            self._publish_status(f"BLOCKED:{step.name}")
            return
        if not result.success:
            self._abort_mission(f"Step '{step.name}' failed: {result.message}")
            return
        then()

    def _after(self, seconds: float, action) -> None:
        def go() -> None:
            with self._lock:
                self._cancel_hold_timer_locked()
            action()

        with self._lock:
            if not self._running:
                return
            self._hold_timer = self.create_timer(seconds, go, callback_group=self._cb_group)

    def _on_waypoint_reached(self) -> None:
        if self._mission.steps[self._step_idx].task == APPROACH_WALL:
            self._measure_wall(partial(self._go_to_wall, line_up, self._on_lined_up))
        else:
            self._finish_step()

    def _on_lined_up(self) -> None:
        self._measure_wall(partial(self._go_to_wall, touch, self._on_wall_touched))

    def _on_wall_touched(self) -> None:
        self._wall_missing = False
        self._finish_step()

    def _go_to_wall(self, plan, then, wall) -> None:
        if not self._has_position():
            self._abort_mission("No fresh /odom for the wall position")
            return
        self.get_logger().info(f"Camera: {wall.message}")
        try:
            move = plan(self._pose, wall, self._approach)
        except SkipWall as reason:
            self._skip_wall(str(reason))
            return
        self._drive_to(move.x, move.y, move.yaw, then, move.v_max, move.pos_tol)

    def _skip_wall(self, reason: str) -> None:
        with self._lock:
            if not self._running:
                return
            name = self._mission.steps[self._step_idx].name
            self._wall_missing = True
            self._step_idx += 1
        self.get_logger().warn(f"Skipping '{name}': {reason}")
        self._publish_status(f"SKIPPED:{name}:{reason}")
        self._dispatch_current_step()

    def _measure_wall(self, then) -> None:
        stopped = self.get_clock().now().nanoseconds + int(STAND_STILL * 1e9)
        deadline = stopped + int(MEASURE_TIMEOUT * 1e9)
        problem = "vision_node is not running (launch_camera:=true)"
        answer = None

        def ask() -> None:
            nonlocal answer, problem
            now = self.get_clock().now().nanoseconds
            wall = None
            if answer is not None and answer.done():
                wall, answer = answer.result(), None
                if not wall.success:
                    problem, wall = wall.message, None
                elif Time.from_msg(wall.header.stamp).nanoseconds < stopped:
                    problem, wall = "no new picture since the robot stopped", None
            if wall is None and now <= deadline:
                if answer is None and now >= stopped and self._wall_client.service_is_ready():
                    problem = "vision_node does not answer"
                    answer = self._wall_client.call_async(MeasureWall.Request())
                return
            with self._lock:
                if self._measure_timer is not timer:
                    return
                self._cancel_measure_timer_locked()
            if wall is None:
                self._abort_mission(f"Camera cannot measure: {problem}")
            else:
                then(wall)

        with self._lock:
            if not self._running:
                return
            timer = self.create_timer(0.05, ask, callback_group=self._measure_group)
            self._measure_timer = timer

    def _finish_step(self) -> None:
        with self._lock:
            if not self._running:
                return
            idx = self._step_idx
            total = len(self._mission.steps)
            step = self._mission.steps[idx]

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
