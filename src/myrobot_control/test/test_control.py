"""Unit tests for myrobot_control (speed profile and navigation FSM)."""

import dataclasses
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_control.fsm import NavConfig, NavFSM, NavState, StepStatus
from myrobot_control.profile import TrapezoidalProfile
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


def coast_past(robot):
    robot.x = robot.odom_x = 0.03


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
        self.assertEqual(seq[:3], ["ALIGN", "DRIVE", "SETTLE"])
        self.assertEqual(seq[-1], "ORIENT")
        self.assertNotIn("BRAKE", seq)

    def test_bump_brakes_to_a_stop_before_turning_back(self) -> None:
        res = self.run_scenario("bump")
        self.assertArrived(res)
        states = res.states
        first = states.index("BRAKE")
        last = first
        while states[last + 1] == "BRAKE":
            last += 1
        self.assertEqual(states[first - 1], "DRIVE")
        self.assertEqual(states[last + 1], "ALIGN")

        speeds = [v for state, v, _ in res.trace[first:last + 1]]
        self.assertEqual(speeds[-1], 0.0)
        limit = NavConfig().a_max * DT
        for before, after in zip(speeds, speeds[1:]):
            self.assertLessEqual(before - after, limit + 1e-9)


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
        fsm = NavFSM(NavConfig(max_state_time=0.3))
        robot = ScriptedRobot(yaw=math.pi)
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        outs = run_ticks(fsm, robot, 20)
        self.assertTrue(all(o.status is StepStatus.RUNNING and o.v == 0.0 for o in outs[:-1]))
        self.assertEqual(outs[-1].status, StepStatus.ABORTED)
        self.assertEqual((outs[-1].v, outs[-1].w), (0.0, 0.0))
        self.assertEqual(fsm.state, NavState.IDLE)

    def test_no_progress_aborts(self) -> None:
        fsm = NavFSM(NavConfig(progress_timeout=0.3))
        robot = ScriptedRobot()
        fsm.start(1.0, 0.0, 0.0, now_sec=0.0, current_x=0.0, current_y=0.0)
        outs = run_ticks(fsm, robot, 60)
        self.assertEqual(outs[-1].status, StepStatus.ABORTED)
        self.assertIn("progress", outs[-1].message)
        self.assertEqual((outs[-1].v, outs[-1].w), (0.0, 0.0))

    def test_creep_gives_up_after_max_attempts(self) -> None:
        fsm = NavFSM(NavConfig(creep_timeout=0.2))
        robot = ScriptedRobot(x=0.019, yaw=math.pi)
        res = run_goal(
            fsm, robot, (0.0, 0.0, 0.0),
            on_tick=lambda i, r: coast_past(r) if i == 1 else None,
        )
        self.assertEqual(res.status, StepStatus.ABORTED)
        self.assertIn("short", res.message)
        self.assertEqual(res.sequence, ["SETTLE", "CREEP", "SETTLE", "CREEP", "SETTLE"])

    def test_creeps_backwards_when_the_goal_is_behind(self) -> None:
        fsm = NavFSM(NavConfig(creep_timeout=0.3))
        robot = ScriptedRobot(x=0.015, yaw=0.0)
        res = run_goal(
            fsm, robot, (0.0, 0.0, 0.0),
            on_tick=lambda i, r: coast_past(r) if i == 1 else None,
        )
        creep_speeds = [v for state, v, _ in res.trace if state == "CREEP"]
        self.assertTrue(creep_speeds)
        self.assertLess(min(creep_speeds), 0.0)
        self.assertTrue(all(v <= 0.0 for v in creep_speeds))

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
