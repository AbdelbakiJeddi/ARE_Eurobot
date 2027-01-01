#!/usr/bin/env python3
from __future__ import annotations

import math
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Pose2D, Twist
from myrobot_control.fsm import NavConfig, normalize_angle
from myrobot_hardware.kinematics import GAIN_NAMES, format_gains, parse_tuning_line
from myrobot_interfaces.action import NavigateToPose
from myrobot_interfaces.srv import MeasureWall
from myrobot_vision.images import ros_image_to_bgr
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from myrobot_panel.files import NAV_LIMITS, PanelError, Project, find_project
from myrobot_panel.robot import (
    DRIVE_TESTS,
    REST_SECONDS,
    TEST_SECONDS,
    Guard,
    Record,
)
from myrobot_panel.server import Panel, make_server
from myrobot_panel.simulate import TICK

BAD = ("SKIPPED", "ABORTED", "FAILED", "BLOCKED")
ENDED = ("DONE", "ABORTED", "FAILED")
BOARD_TIMEOUT = 3.0
ODOM_TIMEOUT = 1.0
PICTURE_TIMEOUT = 3.0


class RosRobot:
    name = "real"

    def __init__(self, node: Node) -> None:
        self.record = Record()
        self.guard = Guard()
        self._node = node
        self._lock = threading.Lock()
        self._odom = None
        self._odom_time = self._board_time = self._state_time = -math.inf
        self._wheels = self._wanted = (0.0, 0.0)
        self._state = "IDLE"
        self._gains = {}
        self._running = False
        self._began = self._sampled = 0.0
        self._step = 0
        self._wheel_log = None
        self._drive_log = None
        self._drive_goal = None
        self._wheel_size = None
        self._picture = None
        self._picture_sub = None
        self._picture_asked = self._picture_time = -math.inf

        node.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        node.create_subscription(JointState, "/joint_states", self._on_wheels, 10)
        node.create_subscription(String, "/mission/status", self._on_status, 20)
        node.create_subscription(String, "/tuning/log", self._on_board, 50)
        node.create_subscription(
            NavigateToPose.Impl.FeedbackMessage, "/navigate_to_pose/_action/feedback",
            self._on_feedback, 10,
        )
        self._cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
        self._gains_pub = node.create_publisher(String, "/tuning/set", 10)
        self._navigator = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        self._start = node.create_client(Trigger, "/mission/start")
        self._abort = node.create_client(Trigger, "/mission/abort")
        self._measure = node.create_client(MeasureWall, "/vision/measure_wall")
        self._mission_settings = node.create_client(
            SetParameters, "/mission_runner_node/set_parameters")
        self._nav_settings = node.create_client(SetParameters, "/navigator_node/set_parameters")
        self._base_settings = node.create_client(GetParameters, "/base_node/get_parameters")
        node.create_timer(1.0, self._drop_picture)

    def _on_odom(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        with self._lock:
            speed = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
            self._odom, self._odom_time = (p.x, p.y, yaw), now
            if now - self._sampled < TICK * 0.9:
                return
            self._sampled = now
            if self._drive_log is not None:
                self._drive_log.append([now, p.x, p.y, yaw, *speed])
            if self._running:
                state = self._state if now - self._state_time < 0.2 else "IDLE"
                self.record.add(
                    now - self._began, self._step, state, self._odom,
                    (*speed, *self._wheels), self._wanted,
                )

    def _on_cmd(self, msg: Twist) -> None:
        self._wanted = (msg.linear.x, msg.angular.z)

    def _on_wheels(self, msg: JointState) -> None:
        if len(msg.velocity) >= 2:
            self._wheels = tuple(msg.velocity[:2])

    def _on_feedback(self, msg) -> None:
        self._state, self._state_time = msg.feedback.current_state, time.monotonic()

    def _on_status(self, msg: String) -> None:
        kind, _, rest = msg.data.partition(":")
        with self._lock:
            if not self._running:
                return
            if kind == "RUNNING":
                self._step = int(rest.split("/")[0]) - 1
            self.record.say(time.monotonic() - self._began, msg.data, kind in BAD)
            if kind in ENDED:
                self._running = False

    def _on_board(self, msg: String) -> None:
        line = parse_tuning_line(msg.data)
        if line is None:
            return
        kind, numbers = line
        with self._lock:
            self._board_time = time.monotonic()
            if kind == "G":
                self._gains = {
                    "L": dict(zip(GAIN_NAMES, numbers[:5])), "R": dict(zip(GAIN_NAMES, numbers[5:])),
                }
            elif self._wheel_log is not None:
                self._wheel_log.append(numbers)

    def status(self) -> dict:
        now = time.monotonic()
        with self._lock:
            return {
                "robot": self.name, "connected": now - self._odom_time < ODOM_TIMEOUT,
                "tuning": now - self._board_time < BOARD_TIMEOUT,
                "running": self._running, "gains": self._gains,
            }

    def _ready(self, board: bool = False) -> None:
        status = self.status()
        if status["running"]:
            raise PanelError("A mission is running: stop it first")
        if not status["connected"]:
            raise PanelError("The robot sends no position")
        if board and not status["tuning"]:
            raise PanelError("The motor board has the match version. Flash the tuning version.")

    def _call(self, client, request, seconds: float = 2.0):
        if not client.wait_for_service(timeout_sec=1.0):
            raise PanelError(f"{client.srv_name} is not running")
        return self._wait(client.call_async(request), seconds)

    def _wait(self, future, seconds: float, guarded: bool = False):
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        end = time.monotonic() + seconds
        while not done.wait(0.05):
            if guarded:
                self.guard.check()
            if time.monotonic() > end:
                raise PanelError("The robot does not answer")
        return future.result()

    def _set_parameters(self, client, values: dict) -> None:
        parameters = []
        for name, value in values.items():
            if isinstance(value, str):
                setting = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
            else:
                setting = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
            parameters.append(Parameter(name=name, value=setting))
        answer = self._call(client, SetParameters.Request(parameters=parameters))
        for result in answer.results:
            if not result.successful:
                raise PanelError(result.reason or "The robot refused a value")

    def set_nav(self, config: NavConfig) -> None:
        self._set_parameters(
            self._nav_settings, {name: float(getattr(config, name)) for name in NAV_LIMITS})

    def set_gains(self, side: str, gains: dict) -> None:
        if not self.status()["tuning"]:
            raise PanelError("The motor board has the match version. Flash the tuning version.")
        self._gains_pub.publish(String(data=format_gains(side, gains)))
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            in_use = self.status()["gains"].get(side, {})
            if in_use and all(abs(in_use[name] - gains[name]) < 0.002 for name in GAIN_NAMES):
                return
            time.sleep(0.02)
        raise PanelError("The motor board did not take the new values")

    def start(self, path, mission, plan) -> None:
        self._ready()
        self._set_parameters(self._mission_settings, {"mission_file": str(path)})
        self.guard.check_stop()
        self.record.begin(mission, plan)
        with self._lock:
            self._began, self._step, self._running = time.monotonic(), 0, True
        try:
            answer = self._call(self._start, Trigger.Request(), 45.0)
            self.guard.check_stop()
        except PanelError:
            self._running = False
            self._abort.call_async(Trigger.Request())
            raise
        if not answer.success:
            self._running = False
            raise PanelError(answer.message)

    def stop(self) -> None:
        self.guard.stop()
        self._abort.call_async(Trigger.Request())
        goal = self._drive_goal
        if goal is not None:
            goal.cancel_goal_async()
        self._cmd_pub.publish(Twist())

    def _wheel_twist(self, side: str, speed: float) -> Twist:
        if self._wheel_size is None:
            names = ["wheel_radius", "wheel_separation"]
            answer = self._call(self._base_settings, GetParameters.Request(names=names))
            self._wheel_size = [value.double_value for value in answer.values]
        radius, separation = self._wheel_size
        twist = Twist()
        twist.linear.x = radius * speed / 2.0
        twist.angular.z = (-1.0 if side == "L" else 1.0) * radius * speed / separation
        return twist

    def wheel_test(self, side: str, speed: float, seconds: float = TEST_SECONDS) -> list[list]:
        self._ready(board=True)
        twist, rest = self._wheel_twist(side, speed), Twist()
        with self._lock:
            self._wheel_log = []
        try:
            for i in range(round((seconds + REST_SECONDS) / 0.02)):
                self.guard.check()
                self._cmd_pub.publish(twist if i * 0.02 < seconds else rest)
                time.sleep(0.02)
        finally:
            self._cmd_pub.publish(rest)
            with self._lock:
                log, self._wheel_log = self._wheel_log, None
        first = 1 if side == "L" else 5
        moving = next((i for i, line in enumerate(log) if line[first]), None)
        if moving is None:
            raise PanelError("The motor board did not get the speed")
        began = log[moving][0]
        return [[round((line[0] - began) / 1000.0, 3), *line[first:first + 4]] for line in log[moving:]]

    def _cancel(self, sent) -> None:
        goal = sent.result()
        if goal.accepted:
            goal.cancel_goal_async()

    def drive_test(self, name: str) -> tuple[list[list], str]:
        self._ready()
        if not self._navigator.wait_for_server(timeout_sec=1.0):
            raise PanelError("navigator_node is not running")
        (gx, gy, gyaw), _ = DRIVE_TESTS[name]
        x, y, yaw = self._odom
        c, s = math.cos(yaw), math.sin(yaw)
        goal = NavigateToPose.Goal()
        goal.target_pose = Pose2D(x=x + gx * c - gy * s, y=y + gx * s + gy * c, theta=yaw + gyaw)
        with self._lock:
            self._drive_log = []
        sent = self._navigator.send_goal_async(goal)
        try:
            self._drive_goal = self._wait(sent, 2.0, True)
            if not self._drive_goal.accepted:
                raise PanelError("The navigator is busy")
            result = self._wait(self._drive_goal.get_result_async(), 40.0, True).result
        except PanelError:
            sent.add_done_callback(self._cancel)
            raise
        finally:
            self._drive_goal = None
            with self._lock:
                log, self._drive_log = self._drive_log, None
        if not log:
            raise PanelError("The robot sends no position")
        rows, turned = [], 0.0
        for t, px, py, pyaw, v, w in log:
            dx, dy = px - x, py - y
            turned += normalize_angle(pyaw - yaw - turned)
            rows.append([t - log[0][0], dx * c + dy * s, dy * c - dx * s, turned, v, w])
        return [[round(value, 5) for value in row] for row in rows], "" if result.success else result.message

    def _on_picture(self, msg: Image) -> None:
        self._picture, self._picture_time = msg, time.monotonic()

    def _drop_picture(self) -> None:
        if self._picture_sub is not None and time.monotonic() - self._picture_asked > PICTURE_TIMEOUT:
            self._node.destroy_subscription(self._picture_sub)
            self._picture_sub = self._picture = None

    def picture(self) -> bytes | None:
        self._picture_asked = time.monotonic()
        if self._picture_sub is None:
            self._picture_sub = self._node.create_subscription(
                Image, "/vision/image", self._on_picture, 1)
        picture = self._picture
        if picture is None or time.monotonic() - self._picture_time > PICTURE_TIMEOUT:
            return None
        ok, data = cv2.imencode(".jpg", ros_image_to_bgr(picture), [cv2.IMWRITE_JPEG_QUALITY, 75])
        return data.tobytes() if ok else None

    def wall(self) -> dict | None:
        if not self._measure.service_is_ready():
            return None
        wall = self._wait(self._measure.call_async(MeasureWall.Request()), 1.0)
        if not wall.success or not wall.stones:
            return None
        return {"stones": wall.stones, "x": wall.x, "y": wall.y, "yaw": wall.yaw}


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Node("panel_node")
    folder = str(node.declare_parameter("project_dir", "").value)
    port = int(node.declare_parameter("port", 8080).value)
    server = None
    try:
        project = Project(Path(folder) if folder else find_project(Path(__file__).resolve(), Path.cwd()))
        web = Path(get_package_share_directory("myrobot_panel")) / "web"
        server = make_server(Panel(project, RosRobot(node)), web, "0.0.0.0", port)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        node.get_logger().info(f"Robot panel on port {port}, it saves in {project.folder}")
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (PanelError, OSError) as error:
        node.get_logger().error(str(error))
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
