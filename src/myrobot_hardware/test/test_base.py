"""Unit tests for myrobot_hardware.kinematics."""

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_hardware.kinematics import (
    DEFAULT_TICKS_PER_REV,
    EncoderReading,
    WheelOdometry,
    format_gains,
    format_wheel_command,
    parse_feedback_line,
    parse_tuning_line,
    twist_to_wheel_velocities,
    yaw_to_quaternion,
)


class TestSerialProtocol(unittest.TestCase):
    def test_format_command_matches_firmware(self) -> None:
        self.assertEqual(format_wheel_command(2.5, -1.25), "L:2.500,R:-1.250\n")
        self.assertEqual(format_wheel_command(-0.0, 1e-6), "L:0.000,R:0.000\n")

    def test_tuning_lines(self) -> None:
        gains = {"ks": 32.0, "kv": 7.0, "kp": 15.0, "ki": 20.0, "kd": 0.0}
        self.assertEqual(
            format_gains("L", gains), "LP:15.000,LI:20.000,LD:0.000,LKS:32.000,LKV:7.000\n")
        self.assertEqual(
            parse_tuning_line("T:20,5.000,4.900,70.0,67.0,0.000,0.000,0.0,0.0\r"),
            ("T", [20.0, 5.0, 4.9, 70.0, 67.0, 0.0, 0.0, 0.0, 0.0]))
        for bad in ("", "T:1,2", "L:1,2,R:3,4", "G:1,2,3,4,5,6,7,8,9,x", "G:1,2,3,4,5,6,7,8,9,nan"):
            self.assertIsNone(parse_tuning_line(bad))

    def test_parse_valid_feedback(self) -> None:
        line = "L:900,6.283,R:-450,-3.142\r\n"
        reading = parse_feedback_line(line, ticks_per_rev=900.0)
        self.assertIsNotNone(reading)
        assert reading is not None
        self.assertEqual(reading.left_ticks, 900)
        self.assertEqual(reading.right_ticks, -450)
        self.assertAlmostEqual(reading.left_rad, 2.0 * math.pi, places=6)
        self.assertAlmostEqual(reading.right_rad, -math.pi, places=6)
        self.assertAlmostEqual(reading.left_vel, 6.283)
        self.assertAlmostEqual(reading.right_vel, -3.142)

    def test_parse_rejects_garbage_and_nonfinite(self) -> None:
        bad_lines = [
            "",
            "OK",
            "L:10,1.0",
            "L:nan,1.0,R:10,1.0",
            "L:10,inf,R:10,1.0",
            "L:10.5,1.0,R:10,1.0",
            "L:10,1.0,2.0,R:10,1.0",
        ]
        for line in bad_lines:
            self.assertIsNone(parse_feedback_line(line), f"Should reject: {line!r}")


class TestKinematics(unittest.TestCase):
    def test_twist_straight(self) -> None:
        wl, wr = twist_to_wheel_velocities(
            v=0.33, w=0.0, wheel_radius=0.033, wheel_separation=0.264
        )
        self.assertAlmostEqual(wl, 10.0, places=6)
        self.assertAlmostEqual(wr, 10.0, places=6)

    def test_twist_spin_left(self) -> None:
        wl, wr = twist_to_wheel_velocities(
            v=0.0, w=2.0, wheel_radius=0.05, wheel_separation=0.20
        )
        self.assertLess(wl, 0.0)
        self.assertGreater(wr, 0.0)
        self.assertAlmostEqual(wl, -wr, places=6)

    def test_twist_preserves_curvature_on_wheel_saturation(self) -> None:
        wl, wr = twist_to_wheel_velocities(
            v=2.0,
            w=2.0,
            wheel_radius=0.033,
            wheel_separation=0.264,
            max_linear_vel=2.0,
            max_angular_vel=5.0,
            max_wheel_vel=20.0,
        )
        self.assertAlmostEqual(max(abs(wl), abs(wr)), 20.0, places=6)
        orig_l = (2.0 - 2.0 * 0.132) / 0.033
        orig_r = (2.0 + 2.0 * 0.132) / 0.033
        self.assertAlmostEqual(wl / wr, orig_l / orig_r, places=6)

    def test_wheel_odometry_straight_and_turn(self) -> None:
        odom = WheelOdometry(wheel_radius=0.05, wheel_separation=0.20, ticks_per_rev=1000.0)
        odom.update(EncoderReading(5000, 0.0, -3000, 0.0, 0.0, 0.0))
        self.assertEqual((odom.x, odom.y, odom.yaw), (0.0, 0.0, 0.0))

        # 20 wheel turns; one turn rolls the circumference, 2 * pi * radius
        circumference = 2.0 * math.pi * 0.05
        odom.update(EncoderReading(25000, 0.0, 17000, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(odom.x, 20.0 * circumference, places=5)
        self.assertAlmostEqual(odom.y, 0.0, places=5)
        self.assertAlmostEqual(odom.yaw, 0.0, places=5)

        # quarter turn on the spot: each wheel rolls a quarter of the 0.20 m circle
        ticks_90 = round(0.25 * math.pi * 0.20 / circumference * 1000.0)
        odom.update(
            EncoderReading(25000 - ticks_90, 0.0, 17000 + ticks_90, 0.0, 0.0, 0.0)
        )
        self.assertAlmostEqual(odom.x, 20.0 * circumference, places=4)
        self.assertAlmostEqual(odom.y, 0.0, places=4)
        self.assertAlmostEqual(odom.yaw, math.pi / 2.0, places=3)

    def test_odometry_agrees_with_the_commanded_speed(self) -> None:
        radius, separation, ticks = 0.033, 0.264, 900.0
        for v, w in ((0.3, 0.0), (0.0, 1.0), (0.3, 0.5)):
            left, right = twist_to_wheel_velocities(v, w, radius, separation)
            odom = WheelOdometry(radius, separation, ticks)
            for i in range(51):  # one second at 50 Hz
                turns = i / 50.0 / (2.0 * math.pi)
                odom.update(EncoderReading(
                    round(left * turns * ticks), left, round(right * turns * ticks), right, 0.0, 0.0
                ))
            self.assertAlmostEqual(odom.x, v * (math.sin(w) / w if w else 1.0), delta=0.001)
            self.assertAlmostEqual(odom.y, v * ((1.0 - math.cos(w)) / w if w else 0.0), delta=0.001)
            self.assertAlmostEqual(odom.yaw, w, delta=0.005)

    def test_yaw_to_quaternion(self) -> None:
        qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)
        self.assertEqual(qx, 0.0)
        self.assertEqual(qy, 0.0)
        self.assertAlmostEqual(qz, math.sqrt(0.5), places=6)
        self.assertAlmostEqual(qw, math.sqrt(0.5), places=6)

    def _drive(self, odom, readings):
        for left, right in readings:
            line = f"L:{left},0.0,R:{right},0.0"
            pose = odom.update(parse_feedback_line(line, odom.ticks_per_rev))
        return pose

    def test_motor_board_restart_keeps_position(self) -> None:
        for sign in (1, -1):
            odom = WheelOdometry()
            before = self._drive(odom, [(0, 0), (sign * 9000, sign * 9000)])
            self.assertAlmostEqual(before[0], sign * 2.0735, places=3)
            after = self._drive(odom, [(0, 0)])
            self.assertTrue(odom.restarted)
            self.assertEqual(before[:3], after[:3])
            moved = self._drive(odom, [(450, 450)])
            self.assertFalse(odom.restarted)
            self.assertAlmostEqual(moved[0] - before[0], math.pi * odom.wheel_radius, places=6)

    def test_restart_counts_ticks_made_since_boot(self) -> None:
        odom = WheelOdometry()
        before = self._drive(odom, [(0, 0), (-3000, 5000)])
        after = self._drive(odom, [(20, 20)])
        self.assertTrue(odom.restarted)
        step = 20 / 900 * 2 * math.pi * odom.wheel_radius
        self.assertAlmostEqual(math.hypot(after[0] - before[0], after[1] - before[1]), step, places=6)
        self.assertAlmostEqual(after[2], before[2], places=6)

    def test_driving_back_through_zero_is_not_a_restart(self) -> None:
        odom = WheelOdometry()
        for ticks in range(1140, -1141, -57):
            pose = self._drive(odom, [(ticks, ticks)])
            self.assertFalse(odom.restarted)
        self.assertAlmostEqual(pose[0], -2280 / 900 * 2 * math.pi * odom.wheel_radius, places=6)


if __name__ == "__main__":
    unittest.main()
