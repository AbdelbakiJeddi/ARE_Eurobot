"""Trapezoidal linear speed profiler."""

from __future__ import annotations

import math


class TrapezoidalProfile:
    def __init__(self, v_max: float = 0.3, a_max: float = 0.2) -> None:
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.speed = 0.0

    def reset(self) -> None:
        self.speed = 0.0

    def step(self, distance_remaining: float, dt: float) -> float:
        # Discrete-safe braking envelope: guarantees the remaining distance
        # still covers the full braking curve after this step's travel.
        if dt <= 0.0:
            return self.speed

        d = self.a_max * dt
        braking_speed = -d + math.sqrt(
            d * d + 2.0 * self.a_max * max(distance_remaining, 0.0)
        )
        target = min(self.v_max, braking_speed)
        max_delta = self.a_max * dt

        if target > self.speed:
            self.speed = min(target, self.speed + max_delta)
        else:
            self.speed = max(target, self.speed - max_delta)

        return self.speed
