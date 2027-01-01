"""Unit tests for myrobot_control (speed profile and navigation FSM)."""

import dataclasses
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_control.fsm import NavConfig, NavFSM, NavState, StepStatus, TrapezoidalProfile
from myrobot_control.sim import SCENARIOS, ScriptedRobot, SimRobot, run_goal

DT = 0.05
LAG = 0.12


def tick(fsm, robot, t, odom_age=0.0):
    return fsm.step(robot.odom_x, robot.odom_y, robot.yaw, robot.v_meas, robot.yaw_rate, odom_age, t, DT)


def run_ticks(fsm, robot, count, **kwargs):
    outs = []
    for i in range(count):
        outs.append(tick(fsm, robot, i * DT, **kwargs))
        if outs[-1].status is not StepStatus.RUNNING:
            break
    return outs


class TestProfile(unittest.TestCase):
    def test_accel_cruise_and_brake(self) -> None:
        prof = TrapezoidalProfile(v_max=0.5, a_max=0.5)
        dt = 0.05
        self.assertAlmostEqual(prof.step(2.0, dt), 0.025, places=6)

        dist = 1.0
        peak = 0.0
        while dist > 0.0:
            speed = prof.step(dist, dt)
            peak = max(peak, speed)
            dist = max(0.0, dist - speed * dt)
        self.assertAlmostEqual(peak, 0.5, places=6)

        extra_steps = 0
        while prof.speed > 0.0 and extra_steps < 10:
            prof.step(0.0, dt)
            extra_steps += 1
        self.assertAlmostEqual(prof.speed, 0.0, places=6)
        self.assertLessEqual(extra_steps, 3)


class TestSimulatedGoals(unittest.TestCase):
    def run_scenario(self, name, lag=LAG, config=None, robot_kwargs=None):
        start, goal, kick = SCENARIOS[name]
        robot = SimRobot(lag=lag, **(robot_kwargs or {}))
        return run_goal(NavFSM(config), robot, goal, heading_kick=kick, start=start)

    def assertArrived(self, res):
        self.assertTrue(res.arrived, f"{res.status.name}: {res.message}")
        self.assertLessEqual(res.odom_error, NavConfig().pos_tol)
        self.assertLessEqual(res.yaw_error, 1.5 * NavConfig().align_tol)

    def test_all_scenarios_arrive_with_motor_lag(self) -> None:
        for name in SCENARIOS:
            with self.subTest(scenario=name):
                self.assertArrived(self.run_scenario(name))

    def test_arrives_without_lag(self) -> None:
        self.assertArrived(self.run_scenario("straight", lag=0.0))

    def test_arrives_with_slow_motors_and_long_coast(self) -> None:
        res = self.run_scenario("straight", lag=0.25, robot_kwargs={"coast_decel": 0.3})
        self.assertArrived(res)

    def test_straight_leg_settles_before_the_final_turn(self) -> None:
        seq = self.run_scenario("straight").sequence
        self.assertEqual(seq, ["ALIGN", "DRIVE", "SETTLE", "ORIENT"])

    def test_early_braking_needs_no_correction(self) -> None:
        for lag in (0.05, 0.09, LAG):
            for name in ("straight", "turn_90", "offset_start"):
                with self.subTest(lag=lag, scenario=name):
                    self.assertEqual(self.run_scenario(name, lag=lag).sequence.count("SETTLE"), 1)
        late = self.run_scenario("straight", config=NavConfig(brake_lead=0.0))
        self.assertGreater(late.sequence.count("SETTLE"), 1)

    def test_bump_brakes_to_a_stop_before_turning_back(self) -> None:
        res = self.run_scenario("bump")
        self.assertArrived(res)
        states = res.states
        first = states.index("SETTLE")
        last = first
        while states[last + 1] == "SETTLE":
            last += 1
        self.assertEqual(states[first - 1], "DRIVE")
        self.assertEqual(states[last + 1], "ALIGN")

        speeds = [v for state, v, _ in res.trace[first:last + 1]]
        self.assertEqual(speeds[-1], 0.0)
        limit = NavConfig().a_max * DT
        for before, after in zip(speeds, speeds[1:]):
            self.assertLessEqual(before - after, limit + 1e-9)


class WallAhead(SimRobot):
    def __init__(self, wall_x, **kwargs) -> None:
        super().__init__(**kwargs)
        self.wall_x = wall_x

    def _wheel_step(self, speed, target):
        return 0.0 if self.x >= self.wall_x else super()._wheel_step(speed, target)


class LateOdometry(SimRobot):
    def step(self, *args) -> None:
        before = (self.v_meas, self.yaw_rate)
        super().step(*args)
        self.now = (self.v_meas, self.yaw_rate)
        self.v_meas, self.yaw_rate = getattr(self, "last", before)
        self.last = self.now


class TestBlocked(unittest.TestCase):
    def test_wall_in_the_way_is_noticed_quickly(self) -> None:
        robot = WallAhead(0.5, lag=LAG)
        hits = []
        res = run_goal(
            NavFSM(), robot, (1.0, 0.0, 0.0),
            on_tick=lambda i, r: hits.append(i * DT) if r.x >= r.wall_x else None,
        )
        self.assertIs(res.status, StepStatus.BLOCKED)
        self.assertEqual(res.message, "Blocked in DRIVE")
        self.assertLess(res.time - hits[0], 0.5)

    def test_blocked_turn_is_noticed_quickly(self) -> None:
        res = run_goal(NavFSM(), ScriptedRobot(yaw=1.5), (1.0, 0.0, 0.0))
        self.assertIs(res.status, StepStatus.BLOCKED)
        self.assertLess(res.time, 0.5)

    def test_slow_touch_is_never_called_blocked(self) -> None:
        for v_max in (0.05, 0.02):
            with self.subTest(v_max=v_max):
                config = NavConfig(progress_timeout=2.0).for_goal(v_max=v_max)
                res = run_goal(NavFSM(config), WallAhead(0.1, lag=LAG), (0.2, 0.0, 0.0))
                self.assertIs(res.status, StepStatus.ABORTED)
                self.assertIn("progress", res.message)

    def test_no_false_alarm_with_slow_motors_and_late_odometry(self) -> None:
        for lag in (0.0, LAG, 0.25):
            for a_max in (0.2, 0.4, 1.0):
                for name, (start, goal, kick) in SCENARIOS.items():
                    with self.subTest(lag=lag, a_max=a_max, scenario=name):
                        res = run_goal(
                            NavFSM(NavConfig(a_max=a_max)), LateOdometry(lag=lag), goal,
                            heading_kick=kick, start=start,
                        )
                        self.assertTrue(res.arrived, res.message)


class TestBackward(unittest.TestCase):
    def test_drives_back_without_turning_around(self) -> None:
        robot = SimRobot(lag=LAG)
        yaws = []
        res = run_goal(
            NavFSM(), robot, (-0.4, 0.05, 0.0), backward=True,
            on_tick=lambda _i, r: yaws.append(abs(r.yaw)),
        )
        self.assertTrue(res.arrived, res.message)
        self.assertLess(max(yaws), 0.2)
        self.assertLess(res.position_error, NavConfig().pos_tol)
        self.assertLessEqual(max(v for state, v, _ in res.trace if state == "DRIVE"), 0.0)

    def test_bump_while_driving_back(self) -> None:
        res = run_goal(
            NavFSM(), SimRobot(lag=LAG), (-1.0, 0.0, 0.0), backward=True, heading_kick=(2.0, 0.44)
        )
        self.assertTrue(res.arrived, res.message)
        self.assertEqual(res.sequence[:4], ["ALIGN", "DRIVE", "SETTLE", "ALIGN"])


class TestNearlyThere(unittest.TestCase):
    def first_time(self, goal):
        fsm, robot, t = NavFSM(), SimRobot(lag=LAG), 0.0
        fsm.start(*goal, now_sec=0.0, current_x=0.0, current_y=0.0)
        early = None
        while True:
            out = tick(fsm, robot, t)
            if out.status is not StepStatus.RUNNING:
                self.assertIs(out.status, StepStatus.SUCCEEDED)
                return early, t
            if out.nearly_there and early is None:
                early = t
                self.assertLess(out.distance_remaining, 0.06)
            robot.step(out.v, out.w)
            t += DT

    def test_said_shortly_before_the_end(self) -> None:
        early, end = self.first_time((1.0, 0.0, 0.0))
        self.assertGreater(end - early, 0.4)
        self.assertLess(end - early, 2.5)

    def test_waits_for_a_long_final_turn(self) -> None:
        early, end = self.first_time((1.0, 0.0, math.pi / 2))
        self.assertLess(end - early, 1.0)


class TestScriptedStates(unittest.TestCase):
    def test_turn_command_is_proportional_with_a_floor(self) -> None:
        fsm = NavFSM()
        robot = ScriptedRobot()
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        for yaw, expected in ((1.0, -3.0), (0.1, -0.3), (0.025, -0.10), (-0.025, 0.10), (0.01, 0.0)):
            with self.subTest(yaw=yaw):
                robot.yaw = yaw
                self.assertAlmostEqual(tick(fsm, robot, 0.0).w, expected)

    def test_stale_odometry_aborts(self) -> None:
        fsm = NavFSM()
        robot = ScriptedRobot()
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        out = tick(fsm, robot, 0.0, odom_age=0.6)
        self.assertEqual(out.status, StepStatus.ABORTED)
        self.assertEqual((out.v, out.w), (0.0, 0.0))
        self.assertEqual(fsm.state, NavState.IDLE)

    def test_turn_that_never_happens_times_out(self) -> None:
        fsm = NavFSM(NavConfig(max_state_time=0.3, blocked_time=9.0))
        robot = ScriptedRobot(yaw=math.pi)
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        outs = run_ticks(fsm, robot, 20)
        self.assertTrue(all(o.status is StepStatus.RUNNING and o.v == 0.0 for o in outs[:-1]))
        self.assertEqual(outs[-1].status, StepStatus.ABORTED)
        self.assertEqual((outs[-1].v, outs[-1].w), (0.0, 0.0))
        self.assertEqual(fsm.state, NavState.IDLE)

    def test_no_progress_aborts(self) -> None:
        fsm = NavFSM(NavConfig(progress_timeout=0.3, blocked_time=9.0))
        robot = ScriptedRobot()
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        outs = run_ticks(fsm, robot, 60)
        self.assertEqual(outs[-1].status, StepStatus.ABORTED)
        self.assertIn("progress", outs[-1].message)
        self.assertEqual((outs[-1].v, outs[-1].w), (0.0, 0.0))

    def test_gives_up_after_the_last_correction(self) -> None:
        fsm, robot = NavFSM(), ScriptedRobot(x=0.019)

        def roll_away(_i, r) -> None:
            r.odom_x = r.odom_x + 0.01 if fsm.state is NavState.DRIVE else 0.03

        res = run_goal(fsm, robot, (0.0, 0.0, 0.0), on_tick=roll_away)
        self.assertEqual(res.status, StepStatus.ABORTED)
        self.assertIn("short", res.message)
        self.assertEqual(
            res.sequence, ["SETTLE", "ALIGN", "DRIVE", "SETTLE", "ALIGN", "DRIVE", "SETTLE"]
        )

    def test_corrects_backwards_when_the_goal_is_behind(self) -> None:
        robot = SimRobot(lag=LAG)
        yaws = []

        def roll_past(i, r) -> None:
            if i == 1:
                r.x = r.odom_x = 0.03
            yaws.append(abs(r.yaw))

        res = run_goal(NavFSM(), robot, (0.0, 0.0, 0.0), start=(0.015, 0.0, 0.0), on_tick=roll_past)
        self.assertTrue(res.arrived, res.message)
        speeds = [v for state, v, _ in res.trace if state == "DRIVE"]
        self.assertLess(min(speeds), 0.0)
        self.assertLessEqual(max(speeds), 0.0)
        self.assertLess(max(yaws), 0.2)

    def test_starting_on_the_goal_skips_driving(self) -> None:
        res = run_goal(NavFSM(), ScriptedRobot(), (0.005, 0.0, 0.0))
        self.assertTrue(res.arrived, res.message)
        self.assertEqual(res.sequence, ["SETTLE", "ORIENT"])

    def test_cancel_stops_the_goal(self) -> None:
        fsm = NavFSM()
        robot = ScriptedRobot()
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        out = fsm.cancel()
        self.assertEqual(out.status, StepStatus.CANCELED)
        self.assertEqual(fsm.state, NavState.IDLE)
        idle = tick(fsm, robot, 0.0)
        self.assertEqual(idle.status, StepStatus.IDLE)
        self.assertEqual((idle.v, idle.w), (0.0, 0.0))

    def test_live_config_update_changes_speed_limits(self) -> None:
        fsm = NavFSM()
        fsm.update_config(dataclasses.replace(NavConfig(), v_max=0.5, a_max=0.4))
        self.assertEqual((fsm.profile.v_max, fsm.profile.a_max), (0.5, 0.4))


if __name__ == "__main__":
    unittest.main()
