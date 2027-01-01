from __future__ import annotations

from collections import deque

GYRO_WAIT = 10.0
CORD_READINGS = 3


class MatchStart:
    def __init__(self) -> None:
        self._began = None
        self._cord = deque(maxlen=CORD_READINGS)
        self._armed = False

    def reset(self) -> None:
        self._armed = False

    def step(
        self, now: float, missing: str, gyro: bool, choice: str, cord_in: bool
    ) -> tuple[str, bool]:
        if self._began is None:
            self._began = now
        self._cord.append(cord_in)
        steady = len(self._cord) == CORD_READINGS and len(set(self._cord)) == 1

        waiting = ""
        if missing:
            waiting = f"WAITING:{missing}"
        elif not gyro and now - self._began < GYRO_WAIT:
            waiting = "WAITING:gyro"
        elif not choice:
            waiting = "CHOOSE:yellow or blue"
        if waiting:
            self._armed = False
            return waiting, False

        go = False
        if steady:
            go = self._armed and not cord_in
            self._armed = cord_in
        if not self._armed:
            return "WAITING:cord", go
        return f"READY:{choice}" + ("" if gyro else ":no gyro"), False
