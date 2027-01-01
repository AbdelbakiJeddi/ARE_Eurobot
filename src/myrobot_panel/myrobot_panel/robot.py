from __future__ import annotations

from collections import deque
import math
import threading
import time

from myrobot_control.fsm import NavConfig, normalize_angle
from myrobot_control.mission import Mission

from myrobot_panel.files import PanelError
from myrobot_panel.simulate import (
    TICK,
    PerfectRobot,
    Result,
    SlowRobot,
    drive,
    simulate,
)

DRIVE_TESTS = {
    "turn": ((0.0, 0.0, math.pi / 2), 0.0),
    "line": ((1.0, 0.0, 0.0), 0.0),
    "side": ((1.0, 0.0, 0.0), 0.25),
}
TEST_SECONDS = 2.0
REST_SECONDS = 0.5
PAGE_TIMEOUT = 1.5
HISTORY = 20 * 300


def wall_rows(walls) -> list[list]:
    return [[round(w.x, 4), round(w.y, 4), round(w.yaw, 4), w.tag, w.placed] for w in walls]


class Record:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.begin(None, None)

    def begin(self, mission: Mission | None, plan: Result | None) -> None:
        with self._lock:
            self._mission = mission and {
                "name": mission.name, "start": mission.start,
                "steps": [[s.name, s.x, s.y, s.yaw] for s in mission.steps],
                "walls": [wall_rows(walls) for walls in plan.walls],
            }
            self._plan = {}
            for frame in plan.frames if plan else ():
                self._plan.setdefault(frame.step, []).append(frame)
            self._samples = deque(maxlen=HISTORY)
            self._count = 0
            self._messages = []
            self._step_started = {}
            self.run = time.time_ns()

    def say(self, t: float, text: str, bad: bool = False) -> None:
        with self._lock:
            self._messages.append([round(t, 2), text, bad])

    def _wanted(self, t: float, step: int, yaw: float) -> tuple:
        frames = self._plan.get(step)
        if not frames:
            return None, None, None, False, 0
        since = t - self._step_started.setdefault(step, t)
        frame = frames[min(len(frames) - 1, round(since / TICK))]
        wanted_yaw = yaw + normalize_angle(frame.yaw - yaw)
        return round(frame.x, 4), round(frame.y, 4), round(wanted_yaw, 4), frame.loaded, frame.walls

    def add(self, t, step, state, pose, speed, wanted_speed) -> None:
        with self._lock:
            x, y, yaw = pose
            if self._samples:
                yaw = self._samples[-1][5] + normalize_angle(yaw - self._samples[-1][5])
            numbers = [round(v, 4) for v in (x, y, yaw, *speed, *wanted_speed)]
            self._samples.append([round(t, 3), step, state, *numbers, *self._wanted(t, step, yaw)])
            self._count += 1

    def since(self, run: int, seen: int) -> dict:
        with self._lock:
            same = run == self.run
            seen = seen if same else 0
            new = min(max(self._count - seen, 0), len(self._samples))
            samples = list(self._samples)[len(self._samples) - new:]
            return {
                "run": str(self.run), "count": self._count, "samples": samples,
                "messages": list(self._messages),
                **({} if same else {"mission": self._mission}),
            }


class Guard:
    def __init__(self) -> None:
        self._busy = threading.Lock()
        self._stop = threading.Event()
        self._page_seen = 0.0

    def page_is_open(self) -> None:
        self._page_seen = time.monotonic()

    def stop(self) -> None:
        self._stop.set()

    def check_stop(self) -> None:
        if self._stop.is_set():
            raise PanelError("Stopped from the page")

    def check(self) -> None:
        self.check_stop()
        if time.monotonic() - self._page_seen > PAGE_TIMEOUT:
            raise PanelError("The page was closed: test stopped")

    def __enter__(self) -> Guard:
        if not self._busy.acquire(blocking=False):
            raise PanelError("The robot is busy with another test")
        self._stop.clear()
        self.page_is_open()
        return self

    def __exit__(self, *_error) -> None:
        self._busy.release()


def drive_rows(frames) -> list[list]:
    start = frames[0].t
    return [
        [round(f.t - start, 3)] + [round(v, 5) for v in (f.x, f.y, f.yaw, f.v, f.w)] for f in frames
    ]


def perfect_drive(goal, config: NavConfig) -> list[list]:
    frames, _ = drive(PerfectRobot(), config, goal)
    return drive_rows(frames)


class ExampleWheel:
    START_POWER, POWER_PER_SPEED, LAG = 28.0, 7.0, 0.10

    def __init__(self, gains: dict, strength: float) -> None:
        self.gains, self.strength = gains, strength
        self.speed = self.angle = self.sum = 0.0
        self.ticks = 0

    def control(self, wanted: float) -> tuple[float, float, float]:
        ticks = math.floor(self.angle * 900.0 / math.tau)
        measured = (ticks - self.ticks) / 900.0 * math.tau / 0.02
        self.ticks = ticks
        if abs(wanted) < 0.001:
            self.sum = 0.0
            return measured, 0.0, 0.0
        g = self.gains
        forward = math.copysign(g["ks"], wanted) + g["kv"] * wanted
        low, high = max(-150.0, -255.0 - forward), min(150.0, 255.0 - forward)
        error = wanted - measured
        self.sum = min(high, max(low, self.sum + g["ki"] * 0.02 * error))
        pid = min(high, max(low, g["kp"] * error + self.sum))
        return measured, forward + pid, forward

    def move(self, power: float) -> None:
        push = abs(power) * self.strength
        for _ in range(20):
            if push < 1.0:
                self.speed = math.copysign(max(0.0, abs(self.speed) - 0.03), self.speed)
            else:
                end = max(0.0, push - self.START_POWER) / self.POWER_PER_SPEED
                self.speed += (math.copysign(end, power) - self.speed) * 0.001 / self.LAG
            self.angle += self.speed * 0.001


class SimulatedRobot:
    name = "simulated"

    def __init__(self, gains: dict, nav: NavConfig) -> None:
        self.record = Record()
        self.guard = Guard()
        self._gains, self._nav = gains, nav
        self._run: threading.Event | None = None

    def _is_running(self) -> bool:
        return self._run is not None and not self._run.is_set()

    def status(self) -> dict:
        return {
            "robot": self.name, "connected": True, "tuning": True,
            "running": self._is_running(), "gains": self._gains,
        }

    def set_gains(self, side: str, gains: dict) -> None:
        self._gains = {**self._gains, side: gains}

    def set_nav(self, config: NavConfig) -> None:
        self._nav = config

    def start(self, _path, mission, plan: Result) -> None:
        self._ready()
        result = simulate(mission, self._nav, SlowRobot)
        self.record.begin(mission, plan)
        self._run = threading.Event()
        threading.Thread(target=self._play, args=(result, self._run), daemon=True).start()

    def _play(self, result: Result, ended: threading.Event) -> None:
        began = time.monotonic()
        messages = list(result.messages)
        for frame in result.frames:
            while messages and messages[0][0] <= frame.t + 1e-6:
                self.record.say(*messages.pop(0))
            self.record.add(
                frame.t, frame.step, frame.state, frame[1:4], frame[4:8], (frame.v_cmd, frame.w_cmd)
            )
            if ended.wait(max(0.0, began + frame.t - time.monotonic())):
                self.record.say(frame.t, "ABORTED:stopped from the page", True)
                return
        for message in messages:
            self.record.say(*message)
        ended.set()

    def stop(self) -> None:
        self.guard.stop()
        if self._run is not None:
            self._run.set()

    def _ready(self) -> None:
        if self._is_running():
            raise PanelError("A mission is running: stop it first")

    def wheel_test(self, side: str, speed: float, seconds: float = TEST_SECONDS) -> list[list]:
        self._ready()
        wheel = ExampleWheel(self._gains[side], 1.25 if side == "L" else 1.15)
        rows = []
        for i in range(round((seconds + REST_SECONDS) / 0.02)):
            wanted = speed if i * 0.02 < seconds else 0.0
            measured, power, forward = wheel.control(wanted)
            wheel.move(power)
            rows.append([round(i * 0.02, 3), wanted, round(measured, 3), round(power, 1), round(forward, 1)])
        return rows

    def drive_test(self, name: str) -> tuple[list[list], str]:
        self._ready()
        goal, push = DRIVE_TESTS[name]
        frames, problem = drive(SlowRobot(), self._nav, goal, push=push)
        return drive_rows(frames), problem

    def picture(self) -> bytes | None:
        return None

    def wall(self) -> dict | None:
        return None


def measure_start_power(robot, side: str, gains: dict) -> dict:
    points = []
    robot.set_gains(side, {**gains, "kp": 0.0, "ki": 0.0, "kd": 0.0})
    try:
        for speed in (2.0, 4.0, 6.0, 8.0, 10.0, 12.0):
            rows = [r for r in robot.wheel_test(side, speed, 1.5) if r[1]][-20:]
            real = sum(r[2] for r in rows) / len(rows)
            if real > 0.3:
                points.append([real, sum(r[3] for r in rows) / len(rows)])
    finally:
        robot.set_gains(side, gains)
    if len(points) < 3:
        raise PanelError("The wheel hardly turns. Check the motor, then try a higher kS.")
    n = len(points)
    x, y = (sum(p[i] for p in points) / n for i in (0, 1))
    spread = sum((p[0] - x) ** 2 for p in points)
    if spread < 1.0:
        raise PanelError("The wheel speed hardly changes. Check the encoder.")
    kv = sum((p[0] - x) * (p[1] - y) for p in points) / spread
    return {"points": points, "kv": round(kv, 2), "ks": round(y - kv * x, 2)}
