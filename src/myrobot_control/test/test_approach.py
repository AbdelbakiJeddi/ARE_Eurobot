import itertools
import math
import pathlib
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_control.approach import ApproachConfig, SkipWall, line_up, touch
from myrobot_control.fsm import NavConfig, NavFSM, normalize_angle
from myrobot_control.sim import SimRobot, run_goal

CONFIG = ApproachConfig()


def seen(x, y=0.0, yaw=0.0, stones=3, standing=False):
    return SimpleNamespace(stones=stones, standing=standing, x=x, y=y, yaw=yaw)


def look(robot, wall):
    dx, dy = wall[0] - robot.x, wall[1] - robot.y
    c, s = math.cos(robot.yaw), math.sin(robot.yaw)
    return seen(dx * c + dy * s, dy * c - dx * s, normalize_angle(wall[2] - robot.yaw))


def drive(robot, move):
    fsm = NavFSM(NavConfig().for_goal(move.v_max, move.pos_tol))
    result = run_goal(fsm, robot, (move.x, move.y, move.yaw), max_time=60.0)
    for _ in range(8):
        robot.step(0.0, 0.0)
    return result


class TestApproach(unittest.TestCase):
    def test_touches_walls_all_around_the_waypoint(self) -> None:
        for lag, distance, side, angle in itertools.product(
            (0.0, 0.12, 0.25), (0.4, 0.6, 0.8), (-0.2, 0.0, 0.2), (-40, -10, 0, 10, 40)
        ):
            with self.subTest(lag=lag, distance=distance, side=side, angle=angle):
                robot = SimRobot(lag=lag)
                robot.reset(1.0, 0.5, 2.5)
                c, s = math.cos(2.5), math.sin(2.5)
                wall = (
                    1.0 + distance * c - side * s,
                    0.5 + distance * s + side * c,
                    2.5 + math.radians(angle),
                )
                pose = (robot.odom_x, robot.odom_y, robot.yaw)
                self.assertTrue(drive(robot, line_up(pose, look(robot, wall), CONFIG)).arrived)

                pose = (robot.odom_x, robot.odom_y, robot.yaw)
                result = drive(robot, touch(pose, look(robot, wall), CONFIG))
                self.assertTrue(result.arrived, result.message)
                self.assertLessEqual(max(v for _, v, _ in result.trace), CONFIG.touch_speed + 1e-9)
                end = look(robot, wall)
                self.assertAlmostEqual(end.x, CONFIG.reach, delta=0.008)
                self.assertLessEqual(abs(end.y), CONFIG.side_tol)
                self.assertLessEqual(abs(end.yaw), CONFIG.yaw_tol)

    def test_skips_what_it_cannot_take(self) -> None:
        pose = (0.0, 0.0, 0.0)
        for plan, wall, reason in (
            (line_up, seen(0.0, stones=0), "no wall"),
            (line_up, seen(0.5, stones=0, standing=True), "standing"),
            (line_up, seen(1.2), "1.20 m away"),
            (line_up, seen(0.5, yaw=1.0), "turned 57"),
            (touch, seen(0.0, stones=0), "no wall"),
            (touch, seen(0.335, y=0.011), "11 mm sideways"),
            (touch, seen(0.335, yaw=-0.04), "-2.3 deg"),
        ):
            with self.subTest(reason=reason), self.assertRaisesRegex(SkipWall, reason):
                plan(pose, wall, CONFIG)

    def test_touch_never_drives_backwards_or_turns(self) -> None:
        self.assertEqual(touch((1.0, 2.0, 0.5), seen(0.15), CONFIG)[:3], (1.0, 2.0, 0.5))

    def test_goal_limits(self) -> None:
        config = NavConfig()
        self.assertEqual(config.for_goal(), config)
        slow = config.for_goal(0.05, 0.005)
        self.assertEqual((slow.v_max, slow.pos_tol, slow.creep_tol), (0.05, 0.005, 0.0025))
        self.assertEqual(config.for_goal(v_max=5.0).v_max, config.v_max)


if __name__ == "__main__":
    unittest.main()
