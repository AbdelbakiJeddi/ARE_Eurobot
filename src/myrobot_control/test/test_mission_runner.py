import math
import pathlib
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_control.fsm import NavConfig, NavFSM, normalize_angle
from myrobot_control.sim import SimRobot, run_goal


class World:
    def __init__(self) -> None:
        self.now = 0.0
        self.robot = SimRobot()
        self.walls = []
        self.camera = "ok"
        self.camera_delay = 0.1
        self.timers = []
        self.goals = []
        self.on_odom = None
        self.hold_goals = False
        self.blocked_goals = 0
        self.held = []
        self.placed = []
        self.cord_in = True
        self.encoders = True
        self.navigator = True
        self.on_imu = None

    def look(self):
        answer = SimpleNamespace(
            success=self.camera == "ok", message=self.camera, header=SimpleNamespace(stamp=self.now),
            stones=0, standing=False, x=0.0, y=0.0, yaw=0.0)
        if self.camera == "old picture":
            answer.success, answer.header.stamp = True, 0.0
        r = self.robot
        for wx, wy, wyaw in self.walls:
            dx, dy = wx - r.x, wy - r.y
            x = dx * math.cos(r.yaw) + dy * math.sin(r.yaw)
            y = dy * math.cos(r.yaw) - dx * math.sin(r.yaw)
            if 0.28 < x < 2.0 and abs(y) < x:
                answer.stones, answer.x, answer.y = 3, x, y
                answer.yaw = normalize_angle(wyaw - r.yaw)
        return answer

    def send_odom(self) -> None:
        r = self.robot
        q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(r.yaw / 2), w=math.cos(r.yaw / 2))
        self.on_odom(SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=r.odom_x, y=r.odom_y), orientation=q))))

    def run(self, seconds: float) -> None:
        end = self.now + seconds
        while self.now < end:
            self.now += 0.05
            if self.encoders:
                self.send_odom()
            for timer in list(self.timers):
                if timer.active and self.now >= timer.due:
                    timer.due = self.now + timer.period
                    timer.callback()


WORLD = World()


class Done:
    def __init__(self, value, ready_at: float = 0.0) -> None:
        self._value, self._ready_at = value, ready_at

    def done(self):
        return WORLD.now >= self._ready_at

    def result(self):
        return self._value

    def add_done_callback(self, callback):
        callback(self)


class Timer:
    def __init__(self, period, callback) -> None:
        self.period, self.callback, self.due, self.active = period, callback, WORLD.now + period, True

    def cancel(self):
        self.active = False


class HeldResult:
    def add_done_callback(self, callback):
        WORLD.held.append(callback)


class Navigator:
    def __init__(self, *_args, **_kwargs) -> None:
        pass

    def wait_for_server(self, timeout_sec):
        return True

    def server_is_ready(self):
        return WORLD.navigator

    def send_goal_async(self, goal, feedback_callback):
        WORLD.goals.append(goal)
        if WORLD.blocked_goals:
            WORLD.blocked_goals -= 1
            result = SimpleNamespace(result=SimpleNamespace(
                success=False, blocked=True, message="Blocked in DRIVE"))
            return Done(SimpleNamespace(accepted=True, get_result_async=lambda: Done(result)))
        if WORLD.hold_goals:
            return Done(SimpleNamespace(
                accepted=True, cancel_goal_async=mock.Mock(), get_result_async=HeldResult))
        p = goal.target_pose
        fsm = NavFSM(NavConfig().for_goal(goal.v_max, goal.pos_tol))
        res = run_goal(
            fsm, WORLD.robot, (p.x, p.y, p.theta), max_time=60.0, backward=goal.backward)
        for _ in range(2):
            feedback_callback(SimpleNamespace(feedback=SimpleNamespace(
                nearly_there=True, current_state="DRIVE", distance_remaining=0.0,
                heading_error=0.0)))
        for _ in range(8):
            WORLD.robot.step(0.0, 0.0)
        result = SimpleNamespace(result=SimpleNamespace(
            success=res.arrived, blocked=False, message=res.message))
        return Done(SimpleNamespace(accepted=True, get_result_async=lambda: Done(result)))


class FakeNode:
    params = {}

    def __init__(self, _name) -> None:
        self.statuses = []

    def declare_parameter(self, name, default):
        self.params = {name: default, **self.params}
        return self.get_parameter(name)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def create_publisher(self, *_args):
        return SimpleNamespace(publish=lambda msg: self.statuses.append(msg.data))

    def create_subscription(self, _type, topic, callback, *_args, **_kwargs):
        setattr(WORLD, {"/odom": "on_odom", "/imu/data_raw": "on_imu"}[topic], callback)

    def create_service(self, *_args, **_kwargs):
        pass

    def create_client(self, _type, name, **_kwargs):
        if name == "/localization/reset_pose":
            def place(request):
                WORLD.placed.append((request.x, request.y, request.yaw))
                WORLD.robot.reset(request.x, request.y, request.yaw)
                WORLD.send_odom()
                return Done(SimpleNamespace(success=True))

            return SimpleNamespace(
                wait_for_service=lambda timeout_sec: True, service_is_ready=lambda: True,
                call_async=place)
        return SimpleNamespace(
            service_is_ready=lambda: WORLD.camera != "off",
            call_async=lambda _req: Done(WORLD.look(), WORLD.now + WORLD.camera_delay))

    def create_timer(self, period, callback, callback_group=None):
        WORLD.timers.append(Timer(period, callback))
        return WORLD.timers[-1]

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(WORLD.now * 1e9)))

    def get_logger(self):
        return mock.Mock()


class Message(SimpleNamespace):
    Goal = Request = SimpleNamespace


class Cord:
    def __init__(self, pin, pull_up) -> None:
        WORLD.cord_pin = (pin, pull_up)

    @property
    def is_pressed(self):
        return WORLD.cord_in


def load_runner():
    def module(**names):
        made = ModuleType("fake")
        made.__dict__.update(names)
        return made

    fakes = {
        "rclpy": module(),
        "rclpy.action": module(ActionClient=Navigator),
        "rclpy.callback_groups": module(
            MutuallyExclusiveCallbackGroup=object, ReentrantCallbackGroup=object),
        "rclpy.executors": module(MultiThreadedExecutor=object),
        "rclpy.node": module(Node=FakeNode),
        "rclpy.qos": module(qos_profile_sensor_data=None),
        "rclpy.time": module(Time=SimpleNamespace(
            from_msg=lambda stamp: SimpleNamespace(nanoseconds=int(stamp * 1e9)))),
        "geometry_msgs": module(), "geometry_msgs.msg": module(Pose2D=Message),
        "myrobot_interfaces": module(), "myrobot_interfaces.action": module(NavigateToPose=Message),
        "myrobot_interfaces.srv": module(MeasureWall=Message, ResetPose=Message),
        "nav_msgs": module(), "nav_msgs.msg": module(Odometry=Message),
        "sensor_msgs": module(), "sensor_msgs.msg": module(Imu=Message),
        "std_msgs": module(), "std_msgs.msg": module(String=Message),
        "std_srvs": module(), "std_srvs.srv": module(Trigger=SimpleNamespace(
            Request=object, Response=object)),
    }
    with mock.patch.dict(sys.modules, fakes):
        sys.modules.pop("myrobot_control.mission_runner_node", None)
        from myrobot_control.mission_runner_node import MissionRunnerNode
    return MissionRunnerNode


MISSION = """
mission: two_walls
steps:
  - {name: wall_1, x: 0.0, y: 0.0, yaw: 0.0, task: APPROACH_WALL}
  - {name: build,  x: 0.3, y: 1.0, yaw: 1.5708, task: PLACE_WALL}
  - {name: wall_2, x: 0.0, y: 1.0, yaw: 3.14159, task: APPROACH_WALL}
  - {name: home,   x: 0.5, y: 0.5, yaw: 0.0}
"""
WALL_1 = (0.6, 0.05, 0.1)
WALL_2 = (-0.6, 1.05, 3.0)


class TestApproachWallStep(unittest.TestCase):
    def setUp(self) -> None:
        WORLD.__init__()

    def start(self, walls, text=MISSION):
        WORLD.walls = list(walls)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = pathlib.Path(folder.name) / "mission.yaml"
        self.path.write_text(text, encoding="utf-8")
        with mock.patch.object(FakeNode, "params", {"mission_file": str(self.path)}):
            self.node = load_runner()()
        WORLD.send_odom()
        self.assertTrue(self.node._begin_mission()[0])

    def visited(self):
        return [s.split(":")[-1] for s in self.node.statuses if s.startswith("RUNNING")]

    def test_both_walls_there(self) -> None:
        self.start([WALL_1, WALL_2])
        WORLD.run(5.0)
        self.assertEqual(self.visited(), ["wall_1", "build", "wall_2", "home"])
        self.assertEqual(self.node.statuses[-1], "DONE:two_walls")
        touches = [g for g in WORLD.goals if g.v_max == 0.05]
        self.assertEqual(len(touches), 2)
        for goal, wall in zip(touches, (WALL_1, WALL_2)):
            distance = math.hypot(goal.target_pose.x - wall[0], goal.target_pose.y - wall[1])
            self.assertAlmostEqual(distance, 0.16, delta=0.005)

    def test_missing_wall_goes_straight_to_the_next_one(self) -> None:
        self.start([WALL_2])
        WORLD.run(5.0)
        self.assertEqual(self.visited(), ["wall_1", "wall_2", "home"])
        self.assertIn("SKIPPED:wall_1:no wall seen", self.node.statuses)
        self.assertEqual(self.node.statuses[-1], "DONE:two_walls")

    def test_no_walls_at_all_still_ends_at_home(self) -> None:
        self.start([])
        WORLD.run(5.0)
        self.assertEqual(self.visited(), ["wall_1", "wall_2", "home"])
        self.assertEqual(self.node.statuses[-1], "DONE:two_walls")

    def test_camera_problem_stops_the_mission(self) -> None:
        for camera, reason in (
            ("off", "vision_node is not running"),
            ("the camera is not calibrated", "not calibrated"),
            ("old picture", "no new picture"),
        ):
            with self.subTest(camera=camera):
                WORLD.__init__()
                WORLD.camera = camera
                self.start([WALL_1])
                WORLD.run(6.0)
                self.assertRegex(self.node.statuses[-1], f"^ABORTED:Camera cannot measure.*{reason}")
                self.assertEqual(len(WORLD.goals), 1)

    def test_camera_that_never_answers_stops_the_mission(self) -> None:
        WORLD.camera_delay = 1000.0
        self.start([WALL_1])
        WORLD.run(6.0)
        self.assertIn("does not answer", self.node.statuses[-1])

    def test_blocked_goal_is_sent_again(self) -> None:
        WORLD.blocked_goals = 2
        self.start([WALL_1, WALL_2])
        WORLD.run(8.0)
        self.assertEqual(self.node.statuses.count("BLOCKED:wall_1"), 2)
        self.assertEqual(self.node.statuses[-1], "DONE:two_walls")

    def test_robot_that_stays_blocked_stops_the_mission(self) -> None:
        WORLD.blocked_goals = 100
        self.start([WALL_1])
        WORLD.run(8.0)
        self.assertEqual(len(WORLD.goals), 4)
        self.assertEqual(self.node.statuses[-1], "ABORTED:Step 'wall_1' failed: Blocked in DRIVE")

    def test_abort_while_waiting_to_try_again(self) -> None:
        WORLD.blocked_goals = 1
        self.start([WALL_1])
        self.node._abort_mission("stop")
        WORLD.run(5.0)
        self.assertEqual(len(WORLD.goals), 1)
        self.assertEqual(self.node.statuses[-1], "ABORTED:stop")

    def test_nearly_there_is_said_once_per_goal(self) -> None:
        self.start([])
        WORLD.run(5.0)
        said = [s for s in self.node.statuses if s.startswith("NEARLY_THERE")]
        self.assertEqual(said, ["NEARLY_THERE:wall_1", "NEARLY_THERE:wall_2", "NEARLY_THERE:home"])

    def test_abort_while_measuring_sends_no_more_goals(self) -> None:
        self.start([WALL_1])
        WORLD.run(0.35)
        self.node._abort_mission("stop")
        WORLD.run(5.0)
        self.assertEqual(self.node.statuses[-1], "ABORTED:stop")
        self.assertEqual(len(WORLD.goals), 1)

    def test_start_position_is_set_before_driving(self) -> None:
        self.start([], "start: {x: 0.25, y: 1.0, yaw: 0.5}\n" + MISSION)
        self.assertEqual(WORLD.placed, [(0.25, 1.0, 0.5)])
        self.assertEqual(WORLD.goals, [])
        WORLD.run(5.0)
        self.assertEqual(self.node.statuses[-1], "DONE:two_walls")

    def test_speed_of_a_step(self) -> None:
        self.start([], MISSION.replace("name: home,", "name: home, speed: 0.1,"))
        WORLD.run(5.0)
        self.assertEqual([g.v_max for g in WORLD.goals], [0.0, 0.0, 0.1])

    def test_mission_file_is_read_again_at_each_start(self) -> None:
        self.start([])
        WORLD.run(5.0)
        self.path.write_text(MISSION.replace("two_walls", "changed"), encoding="utf-8")
        self.assertTrue(self.node._begin_mission()[0])
        WORLD.run(5.0)
        self.assertEqual(self.node.statuses[-1], "DONE:changed")
        self.path.unlink()
        self.assertFalse(self.node._begin_mission()[0])

    def test_late_result_of_an_aborted_mission_is_ignored(self) -> None:
        WORLD.hold_goals = True
        self.start([WALL_1])
        self.node._abort_mission("stop")
        self.node._begin_mission()
        late = SimpleNamespace(result=SimpleNamespace(success=False, message="Goal canceled"))
        WORLD.held[0](Done(late))
        self.assertEqual(self.node.statuses[-1], "RUNNING:1/4:wall_1")

    def test_no_start_without_a_position(self) -> None:
        self.start([])
        WORLD.run(5.0)
        sent = len(WORLD.goals)
        WORLD.encoders = False
        WORLD.run(1.0)
        ok, message = self.node._begin_mission()
        self.assertFalse(ok)
        self.assertIn("position", message)
        self.assertEqual(len(WORLD.goals), sent)


ROUTE = """
mission: route
team: {team}
start: {{x: {x}, y: 1.0, yaw: 0.0}}
steps:
  - {{name: go_{team}, x: {x}, y: 1.3}}
"""


class TestCordStart(unittest.TestCase):
    def setUp(self) -> None:
        WORLD.__init__()
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.files = {}
        for team, x in (("yellow", 0.25), ("blue", 2.75)):
            self.files[team] = pathlib.Path(folder.name) / f"{team}.yaml"
            self.files[team].write_text(ROUTE.format(team=team, x=x), encoding="utf-8")
        self.params = {
            "mission_file": "", "cord_start": True, "cord_pin": 27, "team": "",
            **{f"mission_{team}": str(path) for team, path in self.files.items()},
        }
        self.make()

    def make(self, gpio=None) -> None:
        gpio = gpio or SimpleNamespace(Button=Cord)
        with (
            mock.patch.object(FakeNode, "params", self.params),
            mock.patch.dict(sys.modules, {"gpiozero": gpio}),
        ):
            self.node = load_runner()()

    def ready(self, team) -> None:
        WORLD.on_imu(None)
        self.node.params["team"] = team
        WORLD.run(1.0)

    def test_full_start_for_both_colours(self) -> None:
        for team, x in (("yellow", 0.25), ("blue", 2.75)):
            with self.subTest(team=team):
                self.setUp()
                WORLD.navigator = WORLD.encoders = False
                WORLD.run(0.5)
                self.assertEqual(self.node.statuses[-1], "WAITING:navigator")
                WORLD.navigator = True
                WORLD.run(0.5)
                self.assertEqual(self.node.statuses[-1], "WAITING:encoders")
                WORLD.encoders = True
                WORLD.run(0.5)
                self.assertEqual(self.node.statuses[-1], "WAITING:gyro")
                WORLD.on_imu(None)
                WORLD.run(0.5)
                self.assertEqual(self.node.statuses[-1], "CHOOSE:yellow or blue")
                self.ready(team)
                self.assertEqual(self.node.statuses[-1], f"READY:{team}:route")
                WORLD.run(60.0)
                self.assertEqual((WORLD.placed, WORLD.goals), ([], []))
                WORLD.cord_in = False
                WORLD.run(2.0)
                self.assertEqual(WORLD.placed, [(x, 1.0, 0.0)])
                self.assertEqual(WORLD.goals[0].target_pose.x, x)
                self.assertIn("DONE:route", self.node.statuses)
        self.assertEqual(WORLD.cord_pin, (27, True))

    def test_robot_pushed_before_the_start(self) -> None:
        self.ready("yellow")
        WORLD.robot.reset(0.4, 0.2, 1.0)
        WORLD.run(0.5)
        WORLD.cord_in = False
        WORLD.run(0.25)
        self.assertEqual((WORLD.robot.odom_x, WORLD.robot.odom_y), (0.25, 1.0))

    def test_no_cord_at_power_on_never_leaves(self) -> None:
        WORLD.cord_in = False
        self.ready("yellow")
        WORLD.run(30.0)
        self.assertEqual(self.node.statuses[-1], "WAITING:cord")
        self.assertEqual(WORLD.goals, [])

    def test_colour_changed_before_the_start(self) -> None:
        self.ready("yellow")
        self.ready("blue")
        WORLD.cord_in = False
        WORLD.run(1.0)
        self.assertEqual(WORLD.placed, [(2.75, 1.0, 0.0)])

    def test_wrong_file_is_refused(self) -> None:
        good = self.files["yellow"].read_text(encoding="utf-8")
        for text, reason in (
            (good.replace("team: yellow", "team: blue"), "is for blue"),
            (good.replace("start:", "begin:"), "no start"),
            ("steps: []", "steps"),
        ):
            with self.subTest(reason=reason):
                self.files["yellow"].write_text(text, encoding="utf-8")
                self.make()
                self.ready("yellow")
                self.assertRegex(self.node.statuses[-1], f"^WAITING:mission yellow:.*{reason}")
                WORLD.cord_in = False
                WORLD.run(1.0)
                self.assertEqual(WORLD.goals, [])
                WORLD.cord_in = True

    def test_unknown_colour_is_refused(self) -> None:
        self.ready("green")
        self.assertRegex(self.node.statuses[-1], "^WAITING:mission green")

    def test_aborted_mission_does_not_start_again_alone(self) -> None:
        WORLD.hold_goals = True
        self.ready("yellow")
        WORLD.cord_in = False
        WORLD.run(1.0)
        self.assertEqual(len(WORLD.goals), 1)
        self.node._abort_mission("stop")
        WORLD.run(5.0)
        self.assertEqual(len(WORLD.goals), 1)
        self.assertEqual(self.node.statuses[-1], "WAITING:cord")

    def test_cord_that_cannot_be_read(self) -> None:
        def broken(pin, pull_up):
            raise OSError("no such pin")

        self.make(SimpleNamespace(Button=broken))
        self.assertEqual(self.node.statuses[-1], "FAILED:cord: no such pin")
        self.ready("yellow")
        self.assertEqual(WORLD.goals, [])


if __name__ == "__main__":
    unittest.main()
