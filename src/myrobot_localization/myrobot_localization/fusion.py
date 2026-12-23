"""2D pose EKF: wheel odometry deltas + gyro Z + absolute pose anchors."""

from __future__ import annotations

from dataclasses import dataclass
import math


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _invert_small_matrix(mat: list[list[float]]) -> list[list[float]] | None:
    n = len(mat)
    aug = [row[:] + [1.0 if i == j else 0.0 for j in range(n)] for i, row in enumerate(mat)]

    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot][col]) < 1e-12:
            return None
        if pivot != col:
            aug[col], aug[pivot] = aug[pivot], aug[col]

        div = aug[col][col]
        for j in range(2 * n):
            aug[col][j] /= div

        for r in range(n):
            if r == col:
                continue
            factor = aug[r][col]
            if factor != 0.0:
                for j in range(2 * n):
                    aug[r][j] -= factor * aug[col][j]

    return [row[n:] for row in aug]


@dataclass(frozen=True)
class FusedPose:
    x: float
    y: float
    yaw: float
    v: float
    w: float
    used_gyro: bool


class Pose2DEKF:
    """3-state [x, y, yaw] EKF with Joseph-form covariance updates."""

    def __init__(
        self,
        xy_std_per_m: float = 0.03,
        xy_std_floor: float = 0.002,
        yaw_std_gyro_bias: float = 0.015,
        yaw_std_per_rad: float = 0.01,
        yaw_std_wheel_per_rad: float = 0.08,
    ) -> None:
        self.q_xy_dist = xy_std_per_m ** 2
        self.q_xy_floor = xy_std_floor ** 2
        self.q_yaw_gyro_bias = yaw_std_gyro_bias ** 2
        self.q_yaw_dist = yaw_std_per_rad ** 2
        self.q_yaw_wheel = yaw_std_wheel_per_rad ** 2

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.P: list[list[float]] = [
            [0.01 ** 2, 0.0, 0.0],
            [0.0, 0.01 ** 2, 0.0],
            [0.0, 0.0, 0.02 ** 2],
        ]

    def reset(
        self,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
        std_xy: float = 0.01,
        std_yaw: float = 0.02,
    ) -> None:
        self.x = float(x)
        self.y = float(y)
        self.yaw = normalize_angle(float(yaw))
        p_xy = max(std_xy, 1e-4) ** 2
        p_yaw = max(std_yaw, 1e-4) ** 2
        self.P = [
            [p_xy, 0.0, 0.0],
            [0.0, p_xy, 0.0],
            [0.0, 0.0, p_yaw],
        ]

    def predict(self, ds: float, dtheta: float, dt: float, used_gyro: bool = True) -> None:
        dt_clamped = max(0.0, min(dt, 0.5))
        mid = self.yaw + 0.5 * dtheta
        c = math.cos(mid)
        s = math.sin(mid)

        self.x += ds * c
        self.y += ds * s
        self.yaw = normalize_angle(self.yaw + dtheta)

        P = self.P
        fp = [
            [P[0][j] - ds * s * P[2][j] for j in range(3)],
            [P[1][j] + ds * c * P[2][j] for j in range(3)],
            [P[2][0], P[2][1], P[2][2]],
        ]

        new_P = [
            [fp[0][0] - ds * s * fp[0][2], fp[0][1] + ds * c * fp[0][2], fp[0][2]],
            [fp[1][0] - ds * s * fp[1][2], fp[1][1] + ds * c * fp[1][2], fp[1][2]],
            [fp[2][0] - ds * s * fp[2][2], fp[2][1] + ds * c * fp[2][2], fp[2][2]],
        ]

        q_xy = self.q_xy_floor * dt_clamped + self.q_xy_dist * abs(ds)
        yaw_rate_var = self.q_yaw_dist if used_gyro else self.q_yaw_wheel
        q_yaw = self.q_yaw_gyro_bias * dt_clamped + yaw_rate_var * abs(dtheta)

        new_P[0][0] += q_xy
        new_P[1][1] += q_xy
        new_P[2][2] += q_yaw

        new_P[1][0] = new_P[0][1]
        new_P[2][0] = new_P[0][2]
        new_P[2][1] = new_P[1][2]
        self.P = new_P

    def update_pose(
        self,
        x_meas: float,
        y_meas: float,
        yaw_meas: float | None = None,
        std_xy: float = 0.05,
        std_yaw: float = 0.08,
        mahalanobis_gate: float = 9.21,
    ) -> bool:
        indices = [0, 1] if yaw_meas is None else [0, 1, 2]
        z = [x_meas - self.x, y_meas - self.y]
        r_diag = [max(std_xy, 1e-4) ** 2, max(std_xy, 1e-4) ** 2]
        if yaw_meas is not None:
            z.append(normalize_angle(yaw_meas - self.yaw))
            r_diag.append(max(std_yaw, 1e-4) ** 2)

        m = len(indices)
        S = [
            [self.P[indices[i]][indices[j]] + (r_diag[i] if i == j else 0.0) for j in range(m)]
            for i in range(m)
        ]
        S_inv = _invert_small_matrix(S)
        if S_inv is None:
            return False

        d2 = 0.0
        for i in range(m):
            row_dot = sum(S_inv[i][j] * z[j] for j in range(m))
            d2 += z[i] * row_dot
        if d2 > mahalanobis_gate:
            return False

        K = [
            [
                sum(self.P[r][indices[k]] * S_inv[k][c] for k in range(m))
                for c in range(m)
            ]
            for r in range(3)
        ]

        self.x += sum(K[0][j] * z[j] for j in range(m))
        self.y += sum(K[1][j] * z[j] for j in range(m))
        self.yaw = normalize_angle(self.yaw + sum(K[2][j] * z[j] for j in range(m)))

        KH = [[0.0] * 3 for _ in range(3)]
        for r in range(3):
            for idx_pos, state_idx in enumerate(indices):
                KH[r][state_idx] = K[r][idx_pos]

        I_KH = [
            [(1.0 if r == c else 0.0) - KH[r][c] for c in range(3)]
            for r in range(3)
        ]

        tmp = [
            [sum(I_KH[r][k] * self.P[k][c] for k in range(3)) for c in range(3)]
            for r in range(3)
        ]
        new_P = [
            [
                sum(tmp[r][k] * I_KH[c][k] for k in range(3))
                + sum(K[r][j] * r_diag[j] * K[c][j] for j in range(m))
                for c in range(3)
            ]
            for r in range(3)
        ]
        for r in range(3):
            for c in range(r + 1, 3):
                avg = 0.5 * (new_P[r][c] + new_P[c][r])
                new_P[r][c] = avg
                new_P[c][r] = avg
        self.P = new_P
        return True


class LocalizationFusion:
    """Wheel odometry + gyro-Z integration + absolute pose anchors."""

    def __init__(
        self,
        imu_timeout: float = 0.25,
        gyro_bias: float = 0.0,
        xy_std_per_m: float = 0.03,
        xy_std_floor: float = 0.002,
        yaw_std_gyro_bias: float = 0.015,
        yaw_std_per_rad: float = 0.01,
        yaw_std_wheel_per_rad: float = 0.08,
    ) -> None:
        self.imu_timeout = float(imu_timeout)
        self.gyro_bias = float(gyro_bias)
        self.ekf = Pose2DEKF(
            xy_std_per_m=xy_std_per_m,
            xy_std_floor=xy_std_floor,
            yaw_std_gyro_bias=yaw_std_gyro_bias,
            yaw_std_per_rad=yaw_std_per_rad,
            yaw_std_wheel_per_rad=yaw_std_wheel_per_rad,
        )

        self._has_wheel = False
        self._prev_x_w = 0.0
        self._prev_y_w = 0.0
        self._prev_yaw_w = 0.0
        self._prev_wheel_sec = 0.0

        self._has_imu = False
        self._prev_imu_sec = 0.0
        self._last_gyro_z = 0.0
        self._accum_gyro_yaw = 0.0

    def reset_pose(
        self,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
        std_xy: float = 0.01,
        std_yaw: float = 0.02,
    ) -> None:
        self.ekf.reset(x=x, y=y, yaw=yaw, std_xy=std_xy, std_yaw=std_yaw)
        self._accum_gyro_yaw = 0.0

    def on_imu(self, gyro_z: float, stamp_sec: float) -> None:
        if self._has_imu:
            dt = stamp_sec - self._prev_imu_sec
            if 0.0 < dt <= self.imu_timeout:
                self._accum_gyro_yaw += (gyro_z - self.gyro_bias) * dt
        self._prev_imu_sec = stamp_sec
        self._last_gyro_z = gyro_z
        self._has_imu = True

    def on_wheel_odom(
        self,
        x_w: float,
        y_w: float,
        yaw_w: float,
        v_w: float,
        w_w: float,
        stamp_sec: float,
    ) -> FusedPose | None:
        if not self._has_wheel:
            self._prev_x_w = x_w
            self._prev_y_w = y_w
            self._prev_yaw_w = yaw_w
            self._prev_wheel_sec = stamp_sec
            self._accum_gyro_yaw = 0.0
            self._has_wheel = True
            return None

        dt_wheel = stamp_sec - self._prev_wheel_sec
        if dt_wheel <= 0.0:
            return None

        dx_w = x_w - self._prev_x_w
        dy_w = y_w - self._prev_y_w
        ds = math.cos(self._prev_yaw_w) * dx_w + math.sin(self._prev_yaw_w) * dy_w
        dtheta_wheel = normalize_angle(yaw_w - self._prev_yaw_w)

        imu_fresh = self._has_imu and abs(stamp_sec - self._prev_imu_sec) <= self.imu_timeout
        if imu_fresh:
            dtheta = self._accum_gyro_yaw
            w_out = self._last_gyro_z - self.gyro_bias
            used_gyro = True
        else:
            dtheta = dtheta_wheel
            w_out = w_w
            used_gyro = False

        self._accum_gyro_yaw = 0.0
        self._prev_x_w = x_w
        self._prev_y_w = y_w
        self._prev_yaw_w = yaw_w
        self._prev_wheel_sec = stamp_sec

        self.ekf.predict(ds=ds, dtheta=dtheta, dt=dt_wheel, used_gyro=used_gyro)
        return FusedPose(
            x=self.ekf.x,
            y=self.ekf.y,
            yaw=self.ekf.yaw,
            v=v_w,
            w=w_out,
            used_gyro=used_gyro,
        )

    def on_pose_anchor(
        self,
        x: float,
        y: float,
        yaw: float | None = None,
        std_xy: float = 0.05,
        std_yaw: float = 0.08,
        mahalanobis_gate: float = 11.34,
    ) -> bool:
        return self.ekf.update_pose(
            x_meas=x,
            y_meas=y,
            yaw_meas=yaw,
            std_xy=std_xy,
            std_yaw=std_yaw,
            mahalanobis_gate=mahalanobis_gate,
        )
