from collections import defaultdict
from concurrent.futures import Future
import math
import pathlib
import sys
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock

SRC = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [
    str(SRC / name) for name in ("myrobot_panel", "myrobot_control", "myrobot_hardware")
]

from myrobot_control.fsm import NavConfig
from myrobot_control.mission import load_mission_from_dict
from myrobot_hardware.kinematics import twist_to_wheel_velocities
from myrobot_panel.files import PanelError
from myrobot_panel.simulate import simulate

GAINS = {"kp": 15.0, "ki": 20.0, "kd": 0.0, "ks": 32.0, "kv": 7.0}
MISSION = load_mission_from_dict({
    "mission": "m", "start": {"x": 0.25, "y": 1.0, "yaw": 0.0},
    "steps": [{"name": "a", "x": 0.6, "y": 1.0}, {"name": "b", "x": 0.25, "y": 1.0}],
})


class Message(SimpleNamespace):
    Goal = Request = SimpleNamespace


class Twist:
    def __init__(self, v=0.0, w=0.0) -> None:
        self.linear, self.angular = SimpleNamespace(x=v), SimpleNamespace(z=w)


class Done:
    def __init__(self, value) -> None:
        self.value = value

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self.value


class FakeRobot:
    def __init__(self) -> None:
        self.listeners = defaultdict(list)
        self.calls = []
        self.board = True
        self.pose = [1.0, 0.5, math.pi / 2]
        self.wanted = (0.0, 0.0)
        self.gains = {"L": dict(GAINS), "R": dict(GAINS)}
        self.goal = None
        self.canceled = False
        self.ended = threading.Event()
        self.thread = threading.Thread(target=self.live)

    def send(self, topic, msg):
        for listener in list(self.listeners[topic]):
            listener(msg)

    def live(self):
        ms = 0
        while not self.ended.wait(0.005):
            ms += 20
            x, y, yaw = self.pose
            if self.goal:
                tx, ty = self.goal
                self.pose[0] += (tx - x) * 0.3
                self.pose[1] += (ty - y) * 0.3
            q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
            self.send("/odom", SimpleNamespace(
                pose=SimpleNamespace(pose=SimpleNamespace(
                    position=SimpleNamespace(x=x, y=y), orientation=q)),
                twist=SimpleNamespace(twist=Twist(0.2, 0.0))))
            if self.board:
                left, right = (round(speed, 3) for speed in self.wanted)
                self.send("/tuning/log", Message(
                    data=f"T:{ms},{left},{left},80.0,70.0,{right},{right},80.0,70.0"))
                values = [self.gains[side][name] for side in "LR" for name in GAINS]
                self.send("/tuning/log", Message(data="G:" + ",".join(map(str, values))))

    def publish(self, topic, msg):
        if topic == "/tuning/set":
            side = msg.data[0]
            numbers = [float(part.split(":")[1]) for part in msg.data.split(",")]
            self.gains[side] = dict(zip(GAINS, numbers))
        if topic == "/cmd_vel":
            self.wanted = twist_to_wheel_velocities(msg.linear.x, msg.angular.z, 0.033, 0.264)
        self.send(topic, msg)

    def call(self, name, request):
        self.calls.append((name, request))
        if name.endswith("get_parameters"):
            return SimpleNamespace(values=[SimpleNamespace(double_value=v) for v in (0.033, 0.264)])
        if name.endswith("set_parameters"):
            return SimpleNamespace(results=[SimpleNamespace(successful=True, reason="")])
        return SimpleNamespace(success=True, message="")


class FakeNode:
    def __init__(self, robot) -> None:
        self.robot = robot

    def create_subscription(self, _type, topic, callback, _qos):
        self.robot.listeners[topic].append(callback)

    def create_publisher(self, _type, topic, _qos):
        return SimpleNamespace(publish=lambda msg: self.robot.publish(topic, msg))

    def create_client(self, _type, name):
        return SimpleNamespace(
            srv_name=name, wait_for_service=lambda timeout_sec: True,
            call_async=lambda request: Done(self.robot.call(name, request)))

    def create_timer(self, _period, _callback):
        pass


class FakeNavigator:
    def __init__(self, node, _type, _name) -> None:
        self.robot = node.robot

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal):
        self.robot.goal = (goal.target_pose.x, goal.target_pose.y)
        time.sleep(0.2)
        result = SimpleNamespace(result=SimpleNamespace(success=True, message=""))
        return Done(SimpleNamespace(
            accepted=True, cancel_goal_async=mock.Mock(), get_result_async=lambda: Done(result)))


def load_node():
    def module(**names):
        made = ModuleType("fake")
        made.__dict__.update(names)
        return made

    action = type("NavigateToPose", (), {"Goal": Message, "Impl": Message(FeedbackMessage=None)})
    fakes = {
        "ament_index_python": module(),
        "ament_index_python.packages": module(get_package_share_directory=None),
        "cv2": module(), "geometry_msgs": module(),
        "geometry_msgs.msg": module(Pose2D=Message, Twist=Twist),
        "myrobot_interfaces": module(), "myrobot_interfaces.action": module(NavigateToPose=action),
        "myrobot_interfaces.srv": module(MeasureWall=Message),
        "myrobot_vision": module(), "myrobot_vision.images": module(ros_image_to_bgr=None),
        "nav_msgs": module(), "nav_msgs.msg": module(Odometry=Message),
        "rcl_interfaces": module(),
        "rcl_interfaces.msg": module(
            Parameter=Message, ParameterValue=Message,
            ParameterType=SimpleNamespace(PARAMETER_STRING=4, PARAMETER_DOUBLE=3)),
        "rcl_interfaces.srv": module(GetParameters=Message, SetParameters=Message),
        "rclpy": module(), "rclpy.action": module(ActionClient=FakeNavigator),
        "rclpy.executors": module(MultiThreadedExecutor=None), "rclpy.node": module(Node=None),
        "rclpy.qos": module(qos_profile_sensor_data=None),
        "sensor_msgs": module(), "sensor_msgs.msg": module(Image=Message, JointState=Message),
        "std_msgs": module(), "std_msgs.msg": module(String=Message),
        "std_srvs": module(), "std_srvs.srv": module(Trigger=Message),
    }
    with mock.patch.dict(sys.modules, fakes):
        sys.modules.pop("myrobot_panel.panel_node", None)
        from myrobot_panel import panel_node
    return panel_node


class TestRosRobot(unittest.TestCase):
    def setUp(self) -> None:
        self.fake = FakeRobot()
        self.robot = load_node().RosRobot(FakeNode(self.fake))
        self.fake.thread.start()
        self.addCleanup(self.fake.thread.join)
        self.addCleanup(self.fake.ended.set)
        time.sleep(0.1)

    def test_status(self) -> None:
        status = self.robot.status()
        self.assertTrue(status["connected"] and status["tuning"])
        self.assertEqual(status["gains"]["L"], GAINS)

    def test_new_gains_are_confirmed_by_the_board(self) -> None:
        self.robot.set_gains("R", {**GAINS, "ks": 22.5})
        self.assertEqual(self.fake.gains["R"]["ks"], 22.5)
        self.assertEqual(self.fake.gains["L"]["ks"], 32.0)

    def test_match_version_refuses_tuning(self) -> None:
        self.fake.board = False
        time.sleep(0.05)
        self.robot._board_time = -math.inf
        with self.assertRaisesRegex(PanelError, "match version"):
            self.robot.set_gains("L", GAINS)

    def test_wheel_test_turns_one_wheel_and_stops(self) -> None:
        for side, other in (("L", 1), ("R", 0)):
            turned = []
            self.fake.listeners["/cmd_vel"] = [
                lambda msg: turned.append(twist_to_wheel_velocities(msg.linear.x, msg.angular.z, 0.033, 0.264))]
            with self.robot.guard:
                rows = self.robot.wheel_test(side, 9.0, 0.3)
            self.assertEqual(rows[0][:4], [0.0, 9.0, 9.0, 80.0])
            self.assertEqual(rows[-1][1], 0.0)
            self.assertTrue(all(abs(speeds[other]) < 1e-9 for speeds in turned))
            self.assertEqual(turned[-1], (0.0, 0.0))

    def test_closed_page_or_stop_ends_a_wheel_test(self) -> None:
        for reason, act in (
            ("page was closed", lambda: setattr(self.robot.guard, "_page_seen", 0.0)),
            ("Stopped", self.robot.stop),
        ):
            threading.Timer(0.1, act).start()
            with self.assertRaisesRegex(PanelError, reason), self.robot.guard:
                self.robot.wheel_test("L", 9.0)
            self.assertEqual(self.fake.wanted, (0.0, 0.0))

    def test_drive_test_is_seen_from_its_start(self) -> None:
        with self.robot.guard:
            rows, problem = self.robot.drive_test("line")
        self.assertEqual(problem, "")
        self.assertAlmostEqual(self.fake.goal[0], 1.0, places=6)
        self.assertAlmostEqual(self.fake.goal[1], 1.5, places=6)
        self.assertAlmostEqual(rows[-1][1], 1.0, delta=0.05)
        self.assertAlmostEqual(rows[-1][2], 0.0, delta=0.001)

    def test_stop_before_the_navigator_accepts_cancels_the_drive(self) -> None:
        sent, handle = Future(), SimpleNamespace(accepted=True, cancel_goal_async=mock.Mock())
        self.robot._navigator.send_goal_async = lambda _goal: sent
        threading.Timer(0.1, self.robot.stop).start()
        with self.assertRaisesRegex(PanelError, "Stopped"), self.robot.guard:
            self.robot.drive_test("line")
        handle.cancel_goal_async.assert_not_called()
        sent.set_result(handle)
        handle.cancel_goal_async.assert_called_once()

    def test_stop_while_a_mission_starts(self) -> None:
        plan = simulate(MISSION, NavConfig(), go_home=False)
        call = self.fake.call
        for moment, started in (("/mission_runner_node/set_parameters", 0), ("/mission/start", 1)):
            self.fake.calls.clear()

            def stopped_during(name, request):
                if name == moment:
                    self.robot.stop()
                return call(name, request)

            self.fake.call = stopped_during
            with self.assertRaisesRegex(PanelError, "Stopped"), self.robot.guard:
                self.robot.start("/missions/m.yaml", MISSION, plan)
            names = [name for name, _request in self.fake.calls]
            self.assertEqual(names.count("/mission/start"), started)
            self.assertFalse(self.robot.status()["running"])
            if started:
                self.assertEqual(names[-1], "/mission/abort")

    def test_mission_is_recorded_until_it_ends(self) -> None:
        self.robot.start("/missions/m.yaml", MISSION, simulate(MISSION, NavConfig(), go_home=False))
        name, request = self.fake.calls[0]
        self.assertEqual(name, "/mission_runner_node/set_parameters")
        self.assertEqual(request.parameters[0].value.string_value, "/missions/m.yaml")
        self.fake.send("/mission/status", Message(data="RUNNING:2/2:b"))
        time.sleep(0.15)
        with self.assertRaisesRegex(PanelError, "mission is running"):
            self.robot.wheel_test("L", 5.0)
        self.fake.send("/mission/status", Message(data="DONE:m"))
        log = self.robot.record.since(0, 0)
        self.assertFalse(self.robot.status()["running"])
        self.assertEqual(log["samples"][-1][1], 1)
        self.assertIsNotNone(log["samples"][-1][12])
        self.assertEqual([m[1] for m in log["messages"]], ["RUNNING:2/2:b", "DONE:m"])


if __name__ == "__main__":
    unittest.main()
