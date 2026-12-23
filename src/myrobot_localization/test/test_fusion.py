"""Unit tests for myrobot_localization.fusion."""

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from myrobot_localization.fusion import LocalizationFusion, normalize_angle


def _integrate_wheel(x: float, y: float, yaw: float, ds: float, dtheta: float):
    mid = yaw + 0.5 * dtheta
    return (
        x + ds * math.cos(mid),
        y + ds * math.sin(mid),
        normalize_angle(yaw + dtheta),
    )


class TestLocalizationFusion(unittest.TestCase):
    def test_straight_drive_exact(self) -> None:
        fus = LocalizationFusion()
        xw, yw, yaww = 0.0, 0.0, 0.0
        fus.on_wheel_odom(xw, yw, yaww, 0.0, 0.0, 1.00)

        for step in range(1, 51):
            t = 1.0 + step * 0.02
            fus.on_imu(0.0, t - 0.01)
            fus.on_imu(0.0, t)
            xw, yw, yaww = _integrate_wheel(xw, yw, yaww, 0.01, 0.0)
            pose = fus.on_wheel_odom(xw, yw, yaww, 0.5, 0.0, t)

        assert pose is not None
        self.assertAlmostEqual(pose.x, 0.5, places=5)
        self.assertAlmostEqual(pose.y, 0.0, places=5)
        self.assertAlmostEqual(pose.yaw, 0.0, places=5)
        self.assertTrue(pose.used_gyro)

    def test_gyro_overrides_wheel_heading_drift(self) -> None:
        fus = LocalizationFusion()
        xw, yw, yaww = 0.0, 0.0, 0.0
        fus.on_wheel_odom(xw, yw, yaww, 0.0, 0.0, 0.00)

        dt = 0.02
        w_true = math.pi / 2.0
        fus.on_imu(w_true, 0.0)
        for step in range(1, 51):
            t = step * dt
            fus.on_imu(w_true, t - 0.5 * dt)
            fus.on_imu(w_true, t)
            xw, yw, yaww = _integrate_wheel(xw, yw, yaww, 0.0, 0.5 * w_true * dt)
            pose = fus.on_wheel_odom(xw, yw, yaww, 0.0, 0.5 * w_true, t)

        assert pose is not None
        self.assertTrue(pose.used_gyro)
        self.assertAlmostEqual(pose.yaw, math.pi / 2.0, places=4)
        self.assertAlmostEqual(pose.x, 0.0, places=5)
        self.assertAlmostEqual(pose.y, 0.0, places=5)

    def test_imu_dropout_falls_back_to_wheels_and_recovers(self) -> None:
        fus = LocalizationFusion(imu_timeout=0.25)
        xw, yw, yaww = 0.0, 0.0, 0.0
        fus.on_wheel_odom(xw, yw, yaww, 0.0, 0.0, 0.00)

        for step in range(1, 11):
            t = step * 0.02
            xw, yw, yaww = _integrate_wheel(xw, yw, yaww, 0.0, 0.1)
            pose = fus.on_wheel_odom(xw, yw, yaww, 0.0, 5.0, t)

        assert pose is not None
        self.assertFalse(pose.used_gyro)
        self.assertAlmostEqual(pose.yaw, 1.0, places=4)

        fus.on_imu(0.0, 0.20)
        xw, yw, yaww = _integrate_wheel(xw, yw, yaww, 0.02, 0.0)
        pose2 = fus.on_wheel_odom(xw, yw, yaww, 1.0, 0.0, 0.22)
        assert pose2 is not None
        self.assertTrue(pose2.used_gyro)
        self.assertAlmostEqual(pose2.yaw, 1.0, places=4)

    def test_pose_anchor_nudges_pose_and_rejects_outlier(self) -> None:
        fus = LocalizationFusion()
        fus.ekf.reset(x=1.0, y=0.5, yaw=0.0, std_xy=0.10, std_yaw=0.10)

        accepted_outlier = fus.on_pose_anchor(x=5.0, y=5.0, yaw=0.0, std_xy=0.02, std_yaw=0.02)
        self.assertFalse(accepted_outlier)
        self.assertAlmostEqual(fus.ekf.x, 1.0, places=6)

        var_before = fus.ekf.P[0][0]
        accepted_good = fus.on_pose_anchor(x=1.04, y=0.48, yaw=0.02, std_xy=0.02, std_yaw=0.02)
        self.assertTrue(accepted_good)
        self.assertGreater(fus.ekf.x, 1.02)
        self.assertLess(fus.ekf.y, 0.49)
        self.assertGreater(fus.ekf.yaw, 0.005)
        self.assertLess(fus.ekf.P[0][0], var_before)
        for r in range(3):
            for c in range(3):
                self.assertAlmostEqual(fus.ekf.P[r][c], fus.ekf.P[c][r], places=12)
            self.assertGreater(fus.ekf.P[r][r], 0.0)

    def test_reset_pose_clears_state(self) -> None:
        fus = LocalizationFusion()
        fus.ekf.reset(x=2.0, y=-1.0, yaw=3.0)
        fus.reset_pose(0.0, 0.0, 0.0)
        self.assertEqual((fus.ekf.x, fus.ekf.y, fus.ekf.yaw), (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
