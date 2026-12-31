"""Offline diff-drive simulator for navigator tests (no ROS, no hardware)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from myrobot_control.fsm import StepStatus, normalize_angle

TWO_PI = 2.0 * math.pi


class SimRobot:
    """Differential drive with motor lag, passive coasting on a zero command and
    encoder-quantised velocity feedback."""

    def __init__(
        self,
        lag: float = 0.12,
        coast_decel: float = 1.0,
        control_dt: float = 0.05,
        wheel_radius: float = 0.033,
        wheel_separation: float = 0.264,
        ticks_per_rev: float = 900.0,
        feedback_dt: float = 0.02,
        substep: float = 0.005,
        deadband: float = 0.004,
    ) -> None:
        self.lag = max(lag, 1e-6)
        self.coast_decel = coast_decel
        self.control_dt = control_dt
        self.wheel_radius = wheel_radius
        self.wheel_separation = wheel_separation
        self.ticks_per_rev = ticks_per_rev
        self.feedback_dt = feedback_dt
        self.substep = substep
        self.deadband = deadband
        self._meters_per_tick = TWO_PI * wheel_radius / ticks_per_rev
        self._substeps = int(round(control_dt / substep))
        self._per_window = int(round(feedback_dt / substep))
        self.reset()

    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.odom_x = x
        self.odom_y = y
        self.v_meas = 0.0
        self.yaw_rate = 0.0
        self._left = 0.0
        self._right = 0.0
        self._travel = [0.0, 0.0]
        self._window_ticks = [0, 0]
        self._last_ticks = [0, 0]
        self._prev_window_ticks = [0, 0]

    def _wheel_step(self, speed: float, target: float) -> float:
        if abs(target) < self.deadband:
            if speed == 0.0:
                return 0.0
            return speed - math.copysign(
                min(abs(speed), self.coast_decel * self.substep), speed
            )
        return speed + (target - speed) * min(1.0, self.substep / self.lag)

    def step(self, v_cmd: float, w_cmd: float, heading_kick: float = 0.0) -> None:
        self.yaw += heading_kick
        half_track = 0.5 * self.wheel_separation
        targets = (v_cmd - w_cmd * half_track, v_cmd + w_cmd * half_track)

        for k in range(self._substeps):
            self._left = self._wheel_step(self._left, targets[0])
            self._right = self._wheel_step(self._right, targets[1])
            self.yaw += (self._right - self._left) / self.wheel_separation * self.substep
            self.x += 0.5 * (self._left + self._right) * math.cos(self.yaw) * self.substep
            self.y += 0.5 * (self._left + self._right) * math.sin(self.yaw) * self.substep
            self._travel[0] += self._left * self.substep
            self._travel[1] += self._right * self.substep

            if (k + 1) % self._per_window == 0:
                self._window_ticks = [int(t / self._meters_per_tick) for t in self._travel]
                wheels = [
                    (self._window_ticks[i] - self._last_ticks[i])
                    / self.ticks_per_rev
                    * TWO_PI
                    / self.feedback_dt
                    * self.wheel_radius
                    for i in (0, 1)
                ]
                self.v_meas = 0.5 * (wheels[0] + wheels[1])
                self._last_ticks = list(self._window_ticks)

        self.yaw_rate = (self._right - self._left) / self.wheel_separation
        ds = (
            0.5
            * sum(self._window_ticks[i] - self._prev_window_ticks[i] for i in (0, 1))
            * self._meters_per_tick
        )
        self.odom_x += ds * math.cos(self.yaw)
        self.odom_y += ds * math.sin(self.yaw)
        self._prev_window_ticks = list(self._window_ticks)


class ScriptedRobot:
    """Robot that never moves; tests change its pose by hand."""

    def __init__(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.odom_x = x
        self.odom_y = y
        self.v_meas = 0.0
        self.yaw_rate = 0.0
        self.control_dt = 0.05

    def step(self, v_cmd: float, w_cmd: float, heading_kick: float = 0.0) -> None:
        pass


SCENARIOS = {
    "straight": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), None),
    "turn_90": ((0.0, 0.0, 0.0), (0.0, 1.0, 0.5 * math.pi), None),
    "behind": ((0.0, 0.0, 0.0), (-0.5, 0.0, 0.0), None),
    "close": ((0.0, 0.0, 0.0), (0.15, 0.05, 0.5 * math.pi), None),
    "offset_start": ((0.0, 0.03, 0.0), (0.6, 0.0, 0.0), None),
    "bump": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (3.0, math.radians(25.0))),
}


@dataclass
class SimResult:
    time: float = 0.0
    status: StepStatus = StepStatus.RUNNING
    message: str = ""
    position_error: float = 0.0
    odom_error: float = 0.0
    yaw_error: float = 0.0
    trace: list = field(default_factory=list)

    @property
    def arrived(self) -> bool:
        return self.status is StepStatus.SUCCEEDED

    @property
    def states(self) -> list:
        return [state for state, _, _ in self.trace]

    @property
    def sequence(self) -> list:
        """Visited states in order, without repeats or the final IDLE tick."""
        seq = []
        for state in self.states:
            if state != "IDLE" and (not seq or seq[-1] != state):
                seq.append(state)
        return seq


def run_goal(
    fsm,
    robot,
    goal,
    max_time: float = 30.0,
    heading_kick: tuple | None = None,
    start: tuple | None = None,
    on_tick=None,
    backward: bool = False,
) -> SimResult:
    """Drive `fsm` toward `goal` on `robot`. `heading_kick` is (time_s, angle_rad)."""
    if start is not None:
        robot.reset(*start)
    dt = getattr(robot, "control_dt", 0.05)
    res = SimResult()
    t = 0.0
    kicked = False

    fsm.start(
        goal[0], goal[1], goal[2], now_sec=0.0,
        current_x=robot.odom_x, current_y=robot.odom_y, backward=backward,
    )

    while True:
        out = fsm.step(robot.odom_x, robot.odom_y, robot.yaw, robot.v_meas, robot.yaw_rate, 0.0, t, dt)
        res.trace.append((out.state.name, out.v, out.w))
        if out.status is not StepStatus.RUNNING:
            res.status = out.status
            res.message = out.message
            break
        if t >= max_time:
            res.status = StepStatus.ABORTED
            res.message = f"Not finished within {max_time:.0f} s"
            break
        kick = 0.0
        if heading_kick and not kicked and t >= heading_kick[0]:
            kick = heading_kick[1]
            kicked = True
        if on_tick:
            on_tick(len(res.trace), robot)
        robot.step(out.v, out.w, kick)
        t += dt

    res.time = t
    res.position_error = math.hypot(goal[0] - robot.x, goal[1] - robot.y)
    res.odom_error = math.hypot(goal[0] - robot.odom_x, goal[1] - robot.odom_y)
    res.yaw_error = abs(normalize_angle(goal[2] - robot.yaw))
    return res
