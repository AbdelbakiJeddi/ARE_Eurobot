import http.client
import json
import math
import pathlib
import shutil
import sys
import tempfile
import threading
import time
import unittest

SRC = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / "myrobot_panel"), str(SRC / "myrobot_control")]

from myrobot_control.fsm import NavConfig
from myrobot_panel import table
from myrobot_panel.files import (
    GAINS,
    MISSIONS,
    NAVIGATOR,
    PanelError,
    Project,
    find_project,
    mission_text,
    read_mission,
)
from myrobot_panel.robot import Record, SimulatedRobot, measure_start_power
from myrobot_panel.server import Panel, make_server
from myrobot_panel.simulate import (
    SlowRobot,
    free_spaces,
    simulate,
    what_the_robot_can_do,
)
import yaml


def step(name, x, y, yaw, task=None, backward=False, **more):
    data = {"name": name, "x": x, "y": y, "yaw": math.radians(yaw), "backward": backward, **more}
    return {**data, "task": task} if task else data


def mission_data(**changes):
    return {
        "mission": "example", "team": "yellow", "start": {"x": 0.25, "y": 1.0, "yaw": 0.0},
        "step_back": 0.15, "home_by": 95.0,
        "steps": [
            step("take W1", 0.75, 0.64, -90, "PICK_WALL"),
            step("turn 1", 0.4, 1.0, 0, backward=True),
            step("build C3", 0.634, 1.0, 0, "PLACE_WALL"),
            step("leave", 0.35, 1.0, 0, backward=True),
            step("take W7", 0.75, 1.36, 90, "PICK_WALL"),
            step("turn 2", 0.4, 1.12, 45, backward=True),
            step("build C4", 0.527, 1.276, 45, "PLACE_WALL"),
        ],
        **changes,
    }


def blue_mission():
    data = mission_data(team="blue", start={"x": 2.75, "y": 1.0, "yaw": math.pi})
    for s in data["steps"]:
        s["x"], s["yaw"] = 3.0 - s["x"], math.pi - s["yaw"]
    return data


def run(data, robot_type=None):
    extra = (robot_type,) if robot_type else ()
    return simulate(read_mission(data), NavConfig(), *extra)


class TestSimulation(unittest.TestCase):
    def test_example_works_and_arrives_exactly(self) -> None:
        mission = read_mission(mission_data())
        result = simulate(mission, NavConfig())
        self.assertTrue(result.ok and result.home)
        self.assertLess(result.end, 65.0)
        self.assertEqual([leg.tag for leg in result.legs[:7:2]], ["W1", "W1", "W7", "W7"])
        arrived = next(f for f in result.frames if f.state == "LOOK")
        self.assertAlmostEqual(arrived.x, 0.75, places=6)
        self.assertAlmostEqual(arrived.y, 0.64, places=6)
        self.assertEqual(len(result.walls[-1]), 10)
        self.assertEqual({w.tag for w in result.walls[-1] if w.placed}, {"W1", "W7"})

    def test_blue_is_the_mirror_of_yellow(self) -> None:
        yellow, blue = run(mission_data()), run(blue_mission())
        self.assertTrue(blue.ok and blue.home)
        self.assertAlmostEqual(yellow.end, blue.end, delta=0.3)
        self.assertEqual([leg.tag for leg in yellow.legs], [leg.tag for leg in blue.legs])

    def test_slow_motors_also_get_home(self) -> None:
        for home_by in (95.0, 50.0):
            result = run(mission_data(home_by=home_by), SlowRobot)
            self.assertTrue(result.ok and result.home, result.failed)

    def test_short_time_skips_the_second_wall(self) -> None:
        result = run(mission_data(home_by=50.0))
        self.assertTrue(result.home)
        self.assertLess(result.end, 50.0)
        self.assertEqual([g.step for g in result.legs if g.skipped == "no time"], [3, 4, 5, 6])

    def test_driving_into_a_wall_is_a_crash(self) -> None:
        result = run(mission_data(steps=[step("through", 1.5, 1.0, 90), step("W6", 1.5, 1.5, 90)]))
        self.assertEqual(result.crash[1:], ("wall W6", "W6"))
        self.assertFalse(result.home)

    def test_free_space_at_a_waypoint(self) -> None:
        mission = read_mission(mission_data())
        gap, name = free_spaces(mission, simulate(mission, NavConfig()))[0]
        self.assertAlmostEqual(gap, 0.64 - 0.1655 - 0.11, places=3)
        self.assertEqual(name, "wall W1")

    def test_real_robot_only_drives_there(self) -> None:
        mission = what_the_robot_can_do(read_mission(mission_data()))
        self.assertEqual({s.task for s in mission.steps}, {None})
        result = simulate(mission, NavConfig(), go_home=False)
        self.assertEqual(len(result.walls), 1)
        self.assertEqual(result.frames[-1].step, 6)


class TestWayHome(unittest.TestCase):
    def test_straight_when_nothing_is_there(self) -> None:
        self.assertEqual(table.find_way((1.0, 1.0), (0.25, 1.0), (), False), [(0.25, 1.0)])

    def test_goes_around_a_placed_wall(self) -> None:
        wall = table.Wall(0.85, 1.0, math.pi / 2, "W1", True)
        way = table.find_way((1.3, 1.0), (0.25, 1.0), (wall,), False)
        points = [(1.3, 1.0), *way]
        self.assertGreater(len(way), 1)
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            for i in range(51):
                x, y = ax + (bx - ax) * i / 50, ay + (by - ay) * i / 50
                yaw = math.atan2(by - ay, bx - ax)
                self.assertIsNone(table.find_hit(x, y, yaw, False, (wall,)))

    def test_closed_in(self) -> None:
        walls = tuple(table.Wall(0.85, y, math.pi / 2, "W1", True) for y in (0.2, 0.6, 1.0, 1.4, 1.8))
        self.assertIsNone(table.find_way((1.4, 1.0), (0.25, 1.0), walls, False))


class TestFiles(unittest.TestCase):
    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = pathlib.Path(folder.name)
        for name in (NAVIGATOR, GAINS):
            (self.folder / name).parent.mkdir(parents=True)
            shutil.copy(SRC.parent / name, self.folder / name)
        shutil.copytree(SRC.parent / MISSIONS, self.folder / MISSIONS)
        self.project = Project(self.folder)

    def test_mission_survives_saving(self) -> None:
        data = mission_data()
        data["steps"][1] = step('odd: "name", ü', 0.4, 1.0, 30, backward=True, speed=0.1, hold=2.5)
        mission = read_mission(data)
        again = read_mission(yaml.safe_load(mission_text(mission)))
        self.assertEqual(mission_text(again), mission_text(mission))
        self.assertEqual(again.steps[1].name, 'odd: "name", ü')
        self.assertEqual((again.steps[1].speed, again.steps[1].hold), (0.1, 2.5))
        self.assertEqual((again.start, again.step_back, again.home_by), ((0.25, 1.0, 0.0), 0.15, 95.0))

    def test_saving_never_replaces_silently(self) -> None:
        self.assertTrue(self.project.save_mission("new", mission_data(), False))
        self.assertEqual(self.project.save_mission("new", mission_data(), False), "")
        self.assertTrue(self.project.save_mission("new", mission_data(), True))
        self.assertIn("new", self.project.missions())
        self.assertNotIn("test_square", self.project.missions())

    def test_bad_missions_are_refused(self) -> None:
        for name in ("../x", "a/b", "", "A b", None):
            with self.assertRaises(PanelError):
                self.project.save_mission(name, mission_data(), True)
        far, unknown = mission_data(), mission_data()
        far["steps"][0]["x"] = 3.5
        unknown["steps"][0]["task"] = "FLY"
        for data in (far, unknown, mission_data(steps=[]), mission_data(start=None), mission_data(home_by=-1)):
            with self.assertRaises(PanelError):
                read_mission(data)

    def test_save_gains_changes_only_the_numbers(self) -> None:
        before = (self.folder / GAINS).read_text()
        gains = self.project.gains()
        gains["R"]["ks"] = 22.5
        self.project.save_gains(gains)
        self.assertEqual((self.folder / GAINS).read_text(), before.replace("KS_R 32.0f", "KS_R 22.5f"))
        self.assertEqual(self.project.gains(), gains)
        gains["R"]["ks"] = 1000.0
        with self.assertRaises(PanelError):
            self.project.save_gains(gains)

    def test_save_nav_changes_only_the_numbers(self) -> None:
        before = (self.folder / NAVIGATOR).read_text()
        self.project.save_nav({"v_max": 0.35})
        self.assertEqual((self.folder / NAVIGATOR).read_text(), before.replace("v_max: 0.3\n", "v_max: 0.35\n"))
        self.assertEqual(self.project.nav_config().v_max, 0.35)
        for bad in ({"v_max": 9.0}, {"v_max": True}, {"v_max": math.nan}, {"pos_tol": 0.1}):
            with self.assertRaises(PanelError):
                self.project.save_nav(bad)


class TestRobot(unittest.TestCase):
    def test_record_sends_only_what_is_new(self) -> None:
        record = Record()
        mission = read_mission(mission_data())
        record.begin(mission, simulate(mission, NavConfig()))
        for i in range(5):
            record.add(i * 0.05, 0, "DRIVE", (0.25, 1.0, 0.0), (0, 0, 0, 0), (0.1, 0))
        first = record.since(0, 0)
        self.assertEqual((len(first["samples"]), first["mission"]["name"]), (5, "example"))
        record.add(0.25, 0, "DRIVE", (0.25, 1.0, 0.0), (0, 0, 0, 0), (0.1, 0))
        second = record.since(int(first["run"]), first["count"])
        self.assertEqual(len(second["samples"]), 1)
        self.assertNotIn("mission", second)

    def test_measured_start_power(self) -> None:
        gains = {"ks": 32.0, "kv": 7.0, "kp": 15.0, "ki": 20.0, "kd": 0.0}
        robot = SimulatedRobot({"L": gains, "R": gains}, NavConfig())
        measured = measure_start_power(robot, "L", gains)
        self.assertAlmostEqual(measured["ks"], 28.0 / 1.25, delta=0.5)
        self.assertAlmostEqual(measured["kv"], 7.0 / 1.25, delta=0.1)
        self.assertEqual(robot.status()["gains"]["L"], gains)


class TestServer(unittest.TestCase):
    def setUp(self) -> None:
        project = Project(find_project(SRC))
        self.robot = SimulatedRobot(project.gains(), project.nav_config())
        web = SRC / "myrobot_panel" / "web"
        self.server = make_server(Panel(project, self.robot), web, "127.0.0.1", 0)
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.02}).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def ask(self, path, data=None, kind="application/json"):
        connection = http.client.HTTPConnection(*self.server.server_address, timeout=10)
        self.addCleanup(connection.close)
        if data is None:
            connection.request("GET", path)
        else:
            connection.request("POST", path, json.dumps(data), {"Content-Type": kind})
        answer = connection.getresponse()
        return answer.status, answer.read()

    def test_every_file_of_the_page_is_served(self) -> None:
        for path in (SRC / "myrobot_panel" / "web").iterdir():
            if path.suffix != ".txt":
                self.assertEqual(self.ask("/" + path.name), (200, path.read_bytes()))
        self.assertEqual(self.ask("/")[0], 200)
        for path in ("/../package.xml", "/%2e%2e/package.xml", "/nothing.js", "/api/save_nav"):
            self.assertEqual(self.ask(path)[0], 404)

    def test_simulate(self) -> None:
        code, body = self.ask("/api/simulate", mission_data())
        answer = json.loads(body)
        self.assertEqual((code, answer["ok"], answer["home"]), (200, True, True))
        self.assertEqual(len(answer["gaps"]), 7)
        code, body = self.ask("/api/slow_motors", mission_data())
        self.assertEqual(code, 200)
        self.assertGreater(json.loads(body)["end"], 50.0)

    def test_other_websites_cannot_give_orders(self) -> None:
        self.assertEqual(self.ask("/api/stop", {}, "text/plain")[0], 400)

    def test_wrong_requests_get_a_reason(self) -> None:
        for name, data in (
            ("simulate", {}), ("simulate", {"steps": 5}), ("start", {"name": "../secret"}),
            ("wheel_test", {"side": "L", "speed": 9}), ("drive_test", {"test": "turn", "nav": None}),
            ("drive_test", {"test": "fly", "nav": {}}), ("save_gains", {"L": {}}),
        ):
            code, body = self.ask("/api/" + name, data)
            self.assertEqual(code, 409, (name, body))
            self.assertTrue(json.loads(body)["error"])

    def test_stop_ends_a_running_mission(self) -> None:
        mission = read_mission(mission_data())
        self.robot.start(None, mission, simulate(mission, NavConfig()))
        time.sleep(0.2)
        self.assertTrue(json.loads(self.ask("/api/state?run=0&seen=0")[1])["running"])
        self.ask("/api/stop", {})
        time.sleep(0.1)
        state = json.loads(self.ask("/api/state?run=0&seen=0")[1])
        self.assertFalse(state["running"])
        self.assertEqual(state["messages"][-1][1], "ABORTED:stopped from the page")


if __name__ == "__main__":
    unittest.main()
