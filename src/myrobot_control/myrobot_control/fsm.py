"""Turn-drive-turn navigation FSM: ALIGN, DRIVE, SETTLE, ORIENT."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum, auto
import math


class TrapezoidalProfile:
    def __init__(self, v_max: float = 0.3, a_max: float = 0.2) -> None:
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.speed = 0.0

    def reset(self) -> None:
        self.speed = 0.0

    def step(self, distance_remaining: float, dt: float) -> float:
        if dt <= 0.0:
            return self.speed

        d = self.a_max * dt
        braking_speed = -d + math.sqrt(
            d * d + 2.0 * self.a_max * max(distance_remaining, 0.0)
        )
        target = min(self.v_max, braking_speed)

        if target > self.speed:
            self.speed = min(target, self.speed + d)
        else:
            self.speed = max(target, self.speed - d)

        return self.speed


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class NavState(Enum):
    IDLE = auto()
    ALIGN = auto()
    DRIVE = auto()
    SETTLE = auto()
    ORIENT = auto()


class StepStatus(Enum):
    IDLE = auto()
    RUNNING = auto()
    SUCCEEDED = auto()
    ABORTED = auto()
    CANCELED = auto()
    BLOCKED = auto()


@dataclass(frozen=True)
class NavConfig:
    v_max: float = 0.3
    a_max: float = 0.4
    w_max: float = 3.0
    pos_tol: float = 0.02
    align_tol: float = 0.02
    lin_thresh: float = 0.03
    ang_vel_thresh: float = 0.05
    kp_turn: float = 3.0
    min_w_turn: float = 0.10
    kp_drive: float = 3.0
    kd_drive: float = 0.1
    realign_threshold: float = 0.35
    reverse_angle: float = 1.75
    settle_debounce: int = 3
    settle_timeout: float = 1.5
    brake_lead: float = 0.1
    max_corrections: int = 2
    odom_timeout: float = 0.5
    max_state_time: float = 10.0
    progress_timeout: float = 10.0
    progress_epsilon: float = 0.01
    speed_filter: float = 0.4
    nearly_there_time: float = 0.5
    blocked_time: float = 0.3
    blocked_ratio: float = 0.25
    blocked_min_v: float = 0.1
    blocked_min_w: float = 0.5

    def for_goal(self, v_max: float = 0.0, pos_tol: float = 0.0) -> NavConfig:
        return replace(
            self,
            v_max=min(v_max or self.v_max, self.v_max),
            pos_tol=pos_tol or self.pos_tol,
        )


@dataclass(frozen=True)
class NavStepOutput:
    v: float
    w: float
    status: StepStatus
    state: NavState
    distance_remaining: float
    heading_error: float
    message: str = ""
    nearly_there: bool = False


class NavFSM:
    def __init__(self, config: NavConfig | None = None) -> None:
        self.config = config or NavConfig()
        self.profile = TrapezoidalProfile(self.config.v_max, self.config.a_max)
        self.state = NavState.IDLE
        self._v_filt = 0.0
        self._ok_ticks = 0
        self._cmd = (0.0, 0.0)
        self._backward = False

    def update_config(self, config: NavConfig) -> None:
        self.config = config
        self.profile.v_max = config.v_max
        self.profile.a_max = config.a_max

    def start(
        self,
        target_x: float,
        target_y: float,
        target_yaw: float,
        now_sec: float,
        current_x: float | None = None,
        current_y: float | None = None,
        backward: bool = False,
    ) -> None:
        pose_known = current_x is not None and current_y is not None
        x0 = current_x if pose_known else 0.0
        y0 = current_y if pose_known else 0.0

        self._tx = float(target_x)
        self._ty = float(target_y)
        self._tyaw = float(target_yaw)
        self._bearing = math.atan2(self._ty - y0, self._tx - x0)
        self._corrections = 0
        self._pushed = False
        self._v_filt = 0.0
        self._last_progress = now_sec
        self._moving_at = now_sec
        self._cmd = (0.0, 0.0)
        self._backward = backward
        self.profile.reset()
        self._enter(NavState.ALIGN, now_sec)
        if pose_known and math.hypot(self._tx - x0, self._ty - y0) <= self.config.pos_tol:
            self._enter(NavState.SETTLE, now_sec)

    def cancel(self) -> NavStepOutput:
        return self._finish(StepStatus.CANCELED, "Goal canceled", 0.0, 0.0)

    def step(
        self,
        pose_x: float,
        pose_y: float,
        pose_yaw: float,
        lin_vel: float,
        yaw_rate: float,
        odom_age_sec: float,
        now_sec: float,
        dt: float,
    ) -> NavStepOutput:
        c = self.config
        if self.state is NavState.IDLE:
            return NavStepOutput(0.0, 0.0, StepStatus.IDLE, NavState.IDLE, 0.0, 0.0)

        self._v_filt += c.speed_filter * (abs(lin_vel) - self._v_filt)
        to_go = math.hypot(self._tx - pose_x, self._ty - pose_y)
        bearing = math.atan2(self._ty - pose_y, self._tx - pose_x)

        if odom_age_sec > c.odom_timeout:
            return self._finish(
                StepStatus.ABORTED,
                f"Odometry stale ({odom_age_sec:.2f}s > {c.odom_timeout}s)",
                to_go,
                0.0,
            )

        if self._is_blocked(lin_vel, yaw_rate, now_sec):
            return self._finish(StepStatus.BLOCKED, f"Blocked in {self.state.name}", to_go, 0.0)

        elapsed = now_sec - self._state_entry
        turn_left = abs(normalize_angle(self._tyaw - pose_yaw))
        self._nearly_there = self._time_left(to_go, turn_left) < c.nearly_there_time
        drive_yaw = pose_yaw + math.pi if self._backward else pose_yaw
        way = -1.0 if self._backward else 1.0

        if self.state is NavState.ALIGN:
            if elapsed > c.max_state_time:
                return self._finish(StepStatus.ABORTED, "Turn toward the goal timed out", to_go, 0.0)
            err = normalize_angle(self._bearing - drive_yaw)
            if self._aligned(err, yaw_rate):
                self._bearing = bearing
                self._enter_drive(now_sec, to_go)
                return self._out(to_go, err)
            return self._out(to_go, err, w=self._turn(err))

        if self.state is NavState.DRIVE:
            far = to_go > 3.0 * c.pos_tol
            if far:
                self._bearing = bearing
            err = normalize_angle(self._bearing - drive_yaw)
            self._closest = min(self._closest, to_go)
            self._pushed = far and abs(err) > c.realign_threshold
            passed = not far and to_go > self._closest + 0.5 * c.pos_tol

            if to_go < c.pos_tol or self._pushed or passed:
                self._enter(NavState.SETTLE, now_sec)
                return self._out(to_go, err, v=way * self.profile.step(0.0, dt))

            if to_go < self._best_dist - c.progress_epsilon:
                self._best_dist = to_go
                self._last_progress = now_sec
            elif now_sec - self._last_progress > c.progress_timeout:
                return self._finish(
                    StepStatus.ABORTED,
                    f"No drive progress for {c.progress_timeout:.1f}s",
                    to_go,
                    err,
                )

            v = self.profile.step(to_go - c.brake_lead * self.profile.speed, dt)
            return self._out(to_go, err, v=way * v, w=self._hold(err, yaw_rate))

        if self.state is NavState.SETTLE:
            v = self.profile.step(0.0, dt)
            if self._stopped(v) or elapsed > c.settle_timeout + c.v_max / c.a_max:
                if to_go <= c.pos_tol:
                    self._enter(NavState.ORIENT, now_sec)
                    return self._out(to_go, 0.0)
                if not self._pushed:
                    if self._corrections >= c.max_corrections:
                        return self._finish(
                            StepStatus.ABORTED,
                            f"Stopped {to_go * 100.0:.0f} cm short of the target",
                            to_go,
                            0.0,
                        )
                    self._corrections += 1
                    self._backward = abs(normalize_angle(bearing - pose_yaw)) > c.reverse_angle
                self._bearing = bearing
                self._enter(NavState.ALIGN, now_sec)
                return self._out(to_go, 0.0)
            return self._out(to_go, 0.0, v=way * v)

        if self.state is NavState.ORIENT:
            if elapsed > c.max_state_time:
                return self._finish(StepStatus.ABORTED, "Final turn timed out", to_go, 0.0)
            err = normalize_angle(self._tyaw - pose_yaw)
            if self._aligned(err, yaw_rate):
                return self._finish(StepStatus.SUCCEEDED, "Target pose reached", to_go, err)
            return self._out(to_go, err, w=self._turn(err))

        return NavStepOutput(0.0, 0.0, StepStatus.IDLE, NavState.IDLE, to_go, 0.0)

    def _turn(self, err: float) -> float:
        c = self.config
        if abs(err) < c.align_tol:
            return 0.0
        w = c.kp_turn * err
        if abs(w) < c.min_w_turn:
            w = math.copysign(c.min_w_turn, err)
        return max(-c.w_max, min(c.w_max, w))

    def _hold(self, err: float, yaw_rate: float) -> float:
        c = self.config
        return max(-c.w_max, min(c.w_max, c.kp_drive * err - c.kd_drive * yaw_rate))

    def _time_left(self, to_go: float, turn_left: float) -> float:
        c = self.config
        if self.state is NavState.ALIGN:
            return math.inf
        turning = math.log(max(turn_left / c.align_tol, 1.0)) / c.kp_turn
        return math.sqrt(2.0 * to_go / c.a_max) + turning

    def _is_blocked(self, lin_vel: float, yaw_rate: float, now_sec: float) -> bool:
        c = self.config
        v, w = (abs(cmd) for cmd in self._cmd)
        stuck = (v > c.blocked_min_v and abs(lin_vel) < c.blocked_ratio * v) or (
            w > c.blocked_min_w and abs(yaw_rate) < c.blocked_ratio * w
        )
        if not stuck:
            self._moving_at = now_sec
        return now_sec - self._moving_at > c.blocked_time

    def _aligned(self, err: float, yaw_rate: float) -> bool:
        ok = abs(err) < self.config.align_tol and abs(yaw_rate) < self.config.ang_vel_thresh
        return self._count(ok, 2)

    def _stopped(self, v_cmd: float) -> bool:
        ok = v_cmd <= 0.0 and self._v_filt < self.config.lin_thresh
        return self._count(ok, self.config.settle_debounce)

    def _count(self, ok: bool, needed: int) -> bool:
        self._ok_ticks = self._ok_ticks + 1 if ok else 0
        return self._ok_ticks >= needed

    def _enter(self, state: NavState, now_sec: float) -> None:
        self.state = state
        self._state_entry = now_sec
        self._ok_ticks = 0

    def _enter_drive(self, now_sec: float, to_go: float) -> None:
        self.profile.reset()
        self._best_dist = to_go
        self._closest = to_go
        self._last_progress = now_sec
        self._enter(NavState.DRIVE, now_sec)

    def _finish(
        self, status: StepStatus, message: str, to_go: float, heading_err: float
    ) -> NavStepOutput:
        self.state = NavState.IDLE
        self.profile.reset()
        return NavStepOutput(0.0, 0.0, status, NavState.IDLE, to_go, heading_err, message)

    def _out(
        self, to_go: float, heading_err: float, v: float = 0.0, w: float = 0.0
    ) -> NavStepOutput:
        self._cmd = (v, w)
        return NavStepOutput(
            v, w, StepStatus.RUNNING, self.state, to_go, heading_err, nearly_there=self._nearly_there
        )
