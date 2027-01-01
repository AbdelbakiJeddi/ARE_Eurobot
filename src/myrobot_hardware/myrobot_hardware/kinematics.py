"""Differential-drive kinematics and MCU serial protocol."""

from __future__ import annotations

from dataclasses import dataclass
import math

DEFAULT_WHEEL_RADIUS = 0.033      # m, from the CAD
DEFAULT_WHEEL_SEPARATION = 0.264  # m, from the CAD
DEFAULT_TICKS_PER_REV = 900.0
TWO_PI = 2.0 * math.pi
RESTART_TURNS = 0.1


@dataclass(frozen=True)
class EncoderReading:
    left_ticks: int
    left_vel: float   # rad/s at wheel shaft
    right_ticks: int
    right_vel: float
    left_rad: float
    right_rad: float


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def format_wheel_command(left_vel: float, right_vel: float) -> str:
    left = 0.0 if abs(left_vel) < 1e-4 else left_vel
    right = 0.0 if abs(right_vel) < 1e-4 else right_vel
    return f"L:{left:.3f},R:{right:.3f}\n"


def parse_feedback_line(
    line: str, ticks_per_rev: float = DEFAULT_TICKS_PER_REV
) -> EncoderReading | None:
    stripped = line.strip()
    if not stripped.startswith("L:"):
        return None

    parts = stripped.split(",R:")
    if len(parts) != 2:
        return None

    left_fields = parts[0][2:].split(",")
    right_fields = parts[1].split(",")
    if len(left_fields) != 2 or len(right_fields) != 2:
        return None

    try:
        left_ticks = int(left_fields[0].strip())
        left_vel = float(left_fields[1].strip())
        right_ticks = int(right_fields[0].strip())
        right_vel = float(right_fields[1].strip())
    except ValueError:
        return None

    if not (math.isfinite(left_vel) and math.isfinite(right_vel)):
        return None
    if ticks_per_rev <= 0.0:
        return None

    return EncoderReading(
        left_ticks=left_ticks,
        left_vel=left_vel,
        right_ticks=right_ticks,
        right_vel=right_vel,
        left_rad=(left_ticks / ticks_per_rev) * TWO_PI,
        right_rad=(right_ticks / ticks_per_rev) * TWO_PI,
    )


GAIN_NAMES = ("kp", "ki", "kd", "ks", "kv")
GAIN_LABELS = ("P", "I", "D", "KS", "KV")


def format_gains(side: str, gains: dict[str, float]) -> str:
    parts = (f"{side}{label}:{gains[name]:.3f}" for name, label in zip(GAIN_NAMES, GAIN_LABELS))
    return ",".join(parts) + "\n"


def parse_tuning_line(line: str) -> tuple[str, list[float]] | None:
    kind, _, rest = line.strip().partition(":")
    length = {"T": 9, "G": 10}.get(kind)
    try:
        numbers = [float(part) for part in rest.split(",")]
    except ValueError:
        return None
    if len(numbers) != length or not all(math.isfinite(number) for number in numbers):
        return None
    return kind, numbers


def twist_to_wheel_velocities(
    v: float,
    w: float,
    wheel_radius: float,
    wheel_separation: float,
    max_linear_vel: float = 2.0,
    max_angular_vel: float = 5.0,
    max_wheel_vel: float = 20.0,
) -> tuple[float, float]:
    v_clamped = max(-max_linear_vel, min(max_linear_vel, v))
    w_clamped = max(-max_angular_vel, min(max_angular_vel, w))

    half_track = 0.5 * wheel_separation
    left_vel = (v_clamped - w_clamped * half_track) / wheel_radius
    right_vel = (v_clamped + w_clamped * half_track) / wheel_radius

    peak = max(abs(left_vel), abs(right_vel))
    if peak > max_wheel_vel and peak > 0.0:
        scale = max_wheel_vel / peak
        left_vel *= scale
        right_vel *= scale

    return (left_vel, right_vel)


class WheelOdometry:
    def __init__(
        self,
        wheel_radius: float = DEFAULT_WHEEL_RADIUS,
        wheel_separation: float = DEFAULT_WHEEL_SEPARATION,
        ticks_per_rev: float = DEFAULT_TICKS_PER_REV,
    ) -> None:
        if wheel_radius <= 0.0 or wheel_separation <= 0.0 or ticks_per_rev <= 0.0:
            raise ValueError("Kinematic parameters must be strictly positive")

        self.wheel_radius = float(wheel_radius)
        self.wheel_separation = float(wheel_separation)
        self.ticks_per_rev = float(ticks_per_rev)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0

        self.restarted = False
        self._initialized = False
        self._prev_left_ticks = 0
        self._prev_right_ticks = 0

    def reset(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self._initialized = False

    def _counters_restarted(self, reading: EncoderReading) -> bool:
        limit = RESTART_TURNS * self.ticks_per_rev
        near_zero = max(abs(reading.left_ticks), abs(reading.right_ticks)) <= limit
        jump = max(
            abs(reading.left_ticks - self._prev_left_ticks),
            abs(reading.right_ticks - self._prev_right_ticks),
        )
        return near_zero and jump > limit

    def update(self, reading: EncoderReading) -> tuple[float, float, float, float, float]:
        self.restarted = self._initialized and self._counters_restarted(reading)
        if self.restarted:
            self._prev_left_ticks = 0
            self._prev_right_ticks = 0

        if not self._initialized:
            self._prev_left_ticks = reading.left_ticks
            self._prev_right_ticks = reading.right_ticks
            self._initialized = True
            self.v = 0.5 * (reading.left_vel + reading.right_vel) * self.wheel_radius
            self.w = (
                (reading.right_vel - reading.left_vel)
                * self.wheel_radius
                / self.wheel_separation
            )
            return (self.x, self.y, self.yaw, self.v, self.w)

        metres_per_tick = TWO_PI * self.wheel_radius / self.ticks_per_rev
        d_left = (reading.left_ticks - self._prev_left_ticks) * metres_per_tick
        d_right = (reading.right_ticks - self._prev_right_ticks) * metres_per_tick

        self._prev_left_ticks = reading.left_ticks
        self._prev_right_ticks = reading.right_ticks

        ds = 0.5 * (d_left + d_right)
        dtheta = (d_right - d_left) / self.wheel_separation

        if abs(dtheta) < 1e-6:
            self.x += ds * math.cos(self.yaw)
            self.y += ds * math.sin(self.yaw)
        else:
            radius = ds / dtheta
            self.x += radius * (math.sin(self.yaw + dtheta) - math.sin(self.yaw))
            self.y += radius * (-math.cos(self.yaw + dtheta) + math.cos(self.yaw))

        self.yaw = normalize_angle(self.yaw + dtheta)
        self.v = 0.5 * (reading.left_vel + reading.right_vel) * self.wheel_radius
        self.w = (
            (reading.right_vel - reading.left_vel)
            * self.wheel_radius
            / self.wheel_separation
        )
        return (self.x, self.y, self.yaw, self.v, self.w)
