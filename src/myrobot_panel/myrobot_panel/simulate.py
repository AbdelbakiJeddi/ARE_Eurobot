from __future__ import annotations

from copy import copy, deepcopy
from dataclasses import dataclass, field, replace
from functools import lru_cache
import math
from typing import NamedTuple

from myrobot_control.approach import ApproachConfig, SkipWall, line_up, touch
from myrobot_control.fsm import NavConfig, NavFSM, StepStatus, normalize_angle
from myrobot_control.mission import Mission
from myrobot_control.sim import SimRobot

from myrobot_panel import table

TICK = 0.05
WHEEL_RADIUS = 0.033
HALF_TRACK = 0.132
LOOK_TIME = 0.5
GRIP_TIME = 2.0
DRIVE_LIMIT = 40.0
MATCH_TIME = 100.0
WALL_TASKS = ("APPROACH_WALL", "PICK_WALL")
TASKS = WALL_TASKS + ("PLACE_WALL", "CORRECT_TAG", "CORRECT_EDGE")
ON_THE_ROBOT = ("APPROACH_WALL",)
CAMERA_X, CAMERA_Z, CAMERA_TILT = 0.117, 0.3285, math.radians(29.0)
CAMERA_FOCAL, CAMERA_WIDTH, CAMERA_HEIGHT = 530.0, 640.0, 480.0


class Frame(NamedTuple):
    t: float
    x: float
    y: float
    yaw: float
    v: float
    w: float
    left: float
    right: float
    v_cmd: float
    w_cmd: float
    state: str
    step: int
    loaded: bool
    walls: int


class SeenWall(NamedTuple):
    x: float
    y: float
    yaw: float
    wall: table.Wall
    stones: int = 3
    standing: bool = False


@dataclass
class Leg:
    step: int
    t: float
    skipped: str = ""
    tag: str = ""


@dataclass
class Result:
    frames: list[Frame] = field(default_factory=list)
    walls: list[tuple] = field(default_factory=list)
    legs: list[Leg] = field(default_factory=list)
    messages: list[tuple] = field(default_factory=list)
    way_home: list[tuple] = field(default_factory=list)
    crash: tuple | None = None
    failed: str = ""
    home: bool = False

    @property
    def end(self) -> float:
        return self.frames[-1].t if self.frames else 0.0

    @property
    def ok(self) -> bool:
        return not self.crash and not self.failed


class PerfectRobot:
    def __init__(self) -> None:
        self.reset()

    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self.odom_x = self.x = x
        self.odom_y = self.y = y
        self.yaw = yaw
        self.v_meas = self.yaw_rate = 0.0

    @property
    def wheels(self) -> tuple[float, float]:
        return self.v_meas - self.yaw_rate * HALF_TRACK, self.v_meas + self.yaw_rate * HALF_TRACK

    def step(self, v: float, w: float, heading_kick: float = 0.0) -> None:
        middle = self.yaw + 0.5 * w * TICK
        self.x += v * math.cos(middle) * TICK
        self.y += v * math.sin(middle) * TICK
        self.yaw += w * TICK + heading_kick
        self.odom_x, self.odom_y = self.x, self.y
        self.v_meas, self.yaw_rate = v, w


class SlowRobot(SimRobot):
    @property
    def wheels(self) -> tuple[float, float]:
        return self._left, self._right


def _frame(robot, t, v_cmd=0.0, w_cmd=0.0, state="IDLE", step=-1, loaded=False, walls=0) -> Frame:
    left, right = robot.wheels
    return Frame(
        t, robot.odom_x, robot.odom_y, robot.yaw, (left + right) / 2, (right - left) / 2 / HALF_TRACK,
        left / WHEEL_RADIUS, right / WHEEL_RADIUS, v_cmd, w_cmd, state, step, loaded, walls,
    )


def _arrive_exactly(frames, robot, goal) -> list[Frame]:
    far, turned = [0.0], [0.0]
    for a, b in zip(frames, frames[1:]):
        far.append(far[-1] + math.hypot(b.x - a.x, b.y - a.y))
        turned.append(turned[-1] + abs(b.yaw - a.yaw))
    last, steps = frames[-1], max(len(frames) - 1, 1)
    dx, dy, dyaw = goal[0] - last.x, goal[1] - last.y, normalize_angle(goal[2] - last.yaw)
    out = []
    for i, f in enumerate(frames):
        k = far[i] / far[-1] if far[-1] > 1e-6 else i / steps
        q = turned[i] / turned[-1] if turned[-1] > 1e-6 else i / steps
        out.append(f._replace(x=f.x + dx * k, y=f.y + dy * k, yaw=f.yaw + dyaw * q))
    robot.reset(out[-1].x, out[-1].y, out[-1].yaw)
    return out


def drive(robot, config: NavConfig, goal, t=0.0, v_max=0.0, pos_tol=0.0, backward=False, push=0.0):
    fsm = NavFSM(config.for_goal(v_max, pos_tol))
    fsm.start(*goal, t, robot.odom_x, robot.odom_y, backward)
    frames, start = [], t
    while True:
        out = fsm.step(
            robot.odom_x, robot.odom_y, robot.yaw, robot.v_meas, robot.yaw_rate, 0.0, t, TICK
        )
        frames.append(_frame(robot, t, out.v, out.w, out.state.name))
        if out.status is not StepStatus.RUNNING or t - start > DRIVE_LIMIT:
            break
        robot.step(out.v, out.w, push if push and abs(t - start - 1.5) < TICK / 2 else 0.0)
        t += TICK
    arrived = out.status is StepStatus.SUCCEEDED
    if arrived and isinstance(robot, PerfectRobot):
        frames = _arrive_exactly(frames, robot, goal)
    problem = "" if arrived else out.message or f"not finished in {DRIVE_LIMIT:.0f} s"
    return frames, problem


@lru_cache(maxsize=512)
def _perfect_leg(pose, config: NavConfig, goal, t, v_max, pos_tol, backward):
    robot = PerfectRobot()
    robot.reset(*pose)
    return drive(robot, config, goal, t, v_max, pos_tol, backward)


def _wall_from(robot, wall: table.Wall) -> SeenWall:
    views = []
    for side in (1, -1):
        dx = wall.x + side * math.sin(wall.yaw) * table.STONE_WIDE / 2 - robot.x
        dy = wall.y - side * math.cos(wall.yaw) * table.STONE_WIDE / 2 - robot.y
        c, s = math.cos(robot.yaw), math.sin(robot.yaw)
        yaw = normalize_angle(wall.yaw + side * math.pi / 2 - robot.yaw)
        views.append(SeenWall(dx * c + dy * s, dy * c - dx * s, yaw, wall))
    return min(views, key=lambda w: abs(w.yaw))


def see_wall(robot, walls, config: ApproachConfig) -> SeenWall | None:
    seen = [
        w for w in (_wall_from(robot, wall) for wall in walls)
        if abs(w.yaw) <= config.max_yaw and w.x >= 0.28 and abs(w.y) <= 0.6 * w.x
        and math.hypot(w.x, w.y) <= config.max_distance
    ]
    return min(seen, key=lambda w: math.hypot(w.x, w.y), default=None)


def _pixel(robot, x, y):
    dx, dy = x - robot.x, y - robot.y
    c, s = math.cos(robot.yaw), math.sin(robot.yaw)
    ahead, left = dx * c + dy * s - CAMERA_X, dy * c - dx * s
    ct, st = math.cos(CAMERA_TILT), math.sin(CAMERA_TILT)
    depth = ahead * ct + CAMERA_Z * st
    if depth <= 0.04:
        return None
    return (
        CAMERA_WIDTH / 2 - CAMERA_FOCAL * left / depth,
        CAMERA_HEIGHT / 2 + CAMERA_FOCAL * (CAMERA_Z * ct - ahead * st) / depth,
    )


def sees_floor_tag(robot) -> bool:
    for x, y in table.FLOOR_TAGS:
        if math.hypot(x - robot.x, y - robot.y) >= 1.2:
            continue
        corners = [_pixel(robot, x + a, y + b) for a in (-0.05, 0.05) for b in (-0.05, 0.05)]
        if all(p and 0 <= p[0] <= CAMERA_WIDTH and 0 <= p[1] <= CAMERA_HEIGHT for p in corners):
            return True
    return False


class _Stop(Exception):
    pass


class _Player:
    def __init__(self, mission: Mission, config: NavConfig, robot, go_home: bool) -> None:
        self.mission, self.config, self.robot, self.go_home = mission, config, robot, go_home
        self.approach_config = ApproachConfig()
        self.start = mission.start
        robot.reset(*mission.start)
        self.walls = table.stone_walls(mission.team)
        self.near = None
        self.cargo = None
        self.missing = False
        self.t = 0.0
        self.step = -1
        self.dry = False
        self.result = Result(walls=[self.walls])

    def rehearsal(self) -> _Player:
        other = copy(self)
        other.robot = deepcopy(self.robot)
        other.dry = True
        other.result = Result(walls=[self.walls])
        return other

    def say(self, text: str, bad: bool = False) -> None:
        self.result.messages.append((self.t, text, bad))

    def fail(self, text: str) -> None:
        self.result.failed = text
        self.say(f"ABORTED:{text}", True)
        raise _Stop

    def add(self, frame: Frame) -> None:
        self.t = frame.t
        if self.dry:
            return
        frames, loaded = self.result.frames, self.cargo is not None
        frame = frame._replace(step=self.step, loaded=loaded, walls=len(self.result.walls) - 1)
        moved = not frames or frame[1:4] != frames[-1][1:4] or frame.state != frames[-1].state
        frames.append(frame)
        if not moved:
            return
        pose = (self.robot.x, self.robot.y, self.robot.yaw)
        if isinstance(self.robot, PerfectRobot):
            pose = (frame.x, frame.y, frame.yaw)
        hit = table.find_hit(*pose, loaded, self.walls, self.near, frame.state == "GRIP")
        if hit:
            self.result.crash = (self.t, *hit)
            self.say(f"CRASH:{hit[0]}", True)
            raise _Stop

    def set_walls(self, walls) -> None:
        self.walls = tuple(walls)
        self.result.walls.append(self.walls)

    def drive(self, goal, v_max=0.0, pos_tol=0.0, backward=False) -> None:
        if isinstance(self.robot, PerfectRobot):
            leg = _perfect_leg(self.pose(), self.config, goal, self.t, v_max, pos_tol, backward)
            frames, problem = leg
            self.robot.reset(*frames[-1][1:4])
        else:
            frames, problem = drive(
                self.robot, self.config, goal, self.t, v_max, pos_tol, backward)
        for frame in frames:
            self.add(frame)
        if problem:
            self.fail(problem)

    def wait(self, seconds: float, state: str) -> None:
        for _ in range(round(seconds / TICK)):
            self.add(_frame(self.robot, self.t, state=state))
            self.robot.step(0.0, 0.0)
            self.t += TICK

    def pose(self) -> tuple[float, float, float]:
        return self.robot.odom_x, self.robot.odom_y, self.robot.yaw

    def straight(self, distance: float, v_max: float = 0.0) -> None:
        x, y, yaw = self.pose()
        goal = (x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw)
        self.drive(goal, v_max, 0.005, distance < 0)

    def step_back(self) -> None:
        if self.mission.step_back > 0.0:
            self.straight(-self.mission.step_back)

    def measure(self) -> SeenWall:
        self.wait(LOOK_TIME, "LOOK")
        wall = see_wall(self.robot, self.walls, self.approach_config)
        if wall is None:
            raise SkipWall("no wall seen")
        return wall

    def approach(self) -> None:
        if self.cargo is not None:
            raise SkipWall("it already carries stones")
        move = line_up(self.pose(), self.measure(), self.approach_config)
        self.drive(move[:3], move.v_max, move.pos_tol)
        seen = self.measure()
        move = touch(self.pose(), seen, self.approach_config)
        self.near = seen.wall
        self.drive(move[:3], move.v_max, move.pos_tol)

    def correct(self, task: str) -> None:
        if task == "CORRECT_TAG":
            if self.cargo is not None:
                raise SkipWall("the carried stones block the camera")
            if not sees_floor_tag(self.robot):
                raise SkipWall("no floor tag in the picture")
            self.wait(LOOK_TIME, "LOOK")
        else:
            x, y, yaw = self.pose()
            c, s = math.cos(yaw), math.sin(yaw)
            if min(abs(c), abs(s)) > 0.05:
                raise SkipWall("its back is not square to a table edge")
            if abs(c) > 0.5:
                behind = x if c > 0 else table.WIDTH - x
            else:
                behind = y if s > 0 else table.HEIGHT - y
            if behind - 0.153 > 0.5:
                raise SkipWall("the table edge is too far behind it")
            if behind > 0.153:
                self.straight(0.153 - behind, 0.1)
            self.wait(0.3, "PUSH")
            self.straight(0.1)
        self.say("position corrected")

    def do_task(self, step, leg: Leg) -> None:
        if step.task in WALL_TASKS:
            self.missing = True
            self.approach()
            self.missing = False
            if step.task == "PICK_WALL":
                self.wait(GRIP_TIME, "GRIP")
                self.cargo, leg.tag = self.near, self.near.tag
                self.set_walls(w for w in self.walls if w != self.near)
                self.near = None
                self.say(f"{leg.tag} taken")
                self.step_back()
        elif step.task == "PLACE_WALL":
            if self.cargo is None:
                raise SkipWall("no stones to place")
            self.wait(GRIP_TIME, "GRIP")
            (x, y), = table.place([(table.WALL_CENTRE, 0.0)], self.robot.x, self.robot.y, self.robot.yaw)
            leg.tag = self.cargo.tag
            self.near = table.Wall(x, y, self.robot.yaw + math.pi / 2, leg.tag, True)
            self.cargo = None
            self.set_walls((*self.walls, self.near))
            self.say(f"{leg.tag} placed")
            self.step_back()
            self.near = None
        elif step.task:
            self.correct(step.task)

    def do_step(self, index: int) -> None:
        step = self.mission.steps[index]
        self.step = index
        leg = Leg(index, self.t)
        self.result.legs.append(leg)
        try:
            if self.missing and step.task not in (None, *WALL_TASKS):
                raise SkipWall("no stones to place")
            self.say(f"RUNNING:{index + 1}/{len(self.mission.steps)}:{step.name}")
            self.drive((step.x, step.y, step.yaw), step.speed, backward=step.backward)
            self.near = None
            self.do_task(step, leg)
            self.wait(step.hold, "HOLD")
        except SkipWall as reason:
            leg.skipped = str(reason)
            self.say(f"SKIPPED:{step.name}:{reason}", True)

    def find_way(self, goal) -> list:
        return table.find_way(self.pose()[:2], goal, self.walls, self.cargo is not None)

    def travel(self, points) -> None:
        for px, py in points:
            x, y, yaw = self.pose()
            if math.hypot(px - x, py - y) < 0.01:
                continue
            bearing = math.atan2(py - y, px - x)
            backward = abs(normalize_angle(bearing - yaw)) > math.pi / 2
            self.drive((px, py, bearing + math.pi if backward else bearing), backward=backward)

    def do_group(self, group, jumped: bool) -> None:
        if jumped:
            first = self.mission.steps[group[0]]
            way = self.find_way((first.x, first.y))
            if way is None:
                self.fail("no free way to the next task")
            self.step = group[0]
            self.travel(way[:-1])
        for index in group:
            self.do_step(index)

    def is_home(self) -> bool:
        return self.cargo is None and all(
            abs(x - self.start[0]) <= table.HOME_SIDE and abs(y - self.start[1]) <= table.HOME_SIDE
            for part in table.shape(False)
            for x, y in table.place(part, self.robot.x, self.robot.y, self.robot.yaw)
        )

    def drive_home(self) -> None:
        if not self.go_home or self.is_home():
            return
        self.step = len(self.mission.steps)
        self.result.legs.append(Leg(self.step, self.t))
        way = self.find_way(self.start[:2])
        if way is None:
            self.fail("no free way home")
        self.result.way_home = [self.pose()[:2], *way]
        self.say("RUNNING:go home")
        self.travel(way)

    def in_time(self, group, jumped: bool) -> bool:
        trial = self.rehearsal()
        try:
            trial.do_group(group, jumped)
            trial.drive_home()
        except _Stop:
            pass
        return trial.t <= self.mission.home_by


def _groups(steps) -> list[list[int]]:
    groups, group, holds = [], [], False
    for index, step in enumerate(steps):
        group.append(index)
        holds = holds or step.task == "PICK_WALL"
        if step.task == "PLACE_WALL" or (step.task and not holds):
            groups.append(group)
            group, holds = [], False
    return groups + [group] if group else groups


def _play(mission, config, robot, go_home: bool, save_time: bool) -> Result:
    player = _Player(mission, config, robot, go_home)
    left, jumped = _groups(mission.steps), False
    try:
        while left:
            first = 0
            if save_time:
                first = next(
                    (n for n, g in enumerate(left) if player.in_time(g, jumped or n > 0)), len(left)
                )
            dropped = [index for group in left[:first] for index in group]
            if dropped:
                for index in dropped:
                    player.result.legs.append(Leg(index, player.t, "no time"))
                names = ", ".join(mission.steps[i].name for i in dropped)
                player.say(f"SKIPPED:{names}:no time", True)
                jumped = True
            left = left[first:]
            if left:
                player.do_group(left.pop(0), jumped)
                jumped = False
        player.drive_home()
        player.result.home = player.is_home()
        player.say("DONE")
        player.add(_frame(player.robot, player.t))
    except _Stop:
        pass
    return player.result


def simulate(mission: Mission, config: NavConfig, robot_type=PerfectRobot, go_home=True) -> Result:
    result = _play(mission, config, robot_type(), go_home, False)
    if not go_home or (result.home and result.end <= mission.home_by):
        return result
    return _play(mission, config, robot_type(), go_home, True)


def what_the_robot_can_do(mission: Mission) -> Mission:
    steps = [s if s.task in ON_THE_ROBOT else replace(s, task=None) for s in mission.steps]
    return replace(mission, steps=steps, step_back=0.0)


def free_spaces(mission: Mission, result: Result) -> list[tuple[float, str]]:
    first = {}
    for frame in result.frames:
        first.setdefault(frame.step, frame)
    spaces = []
    for index, step in enumerate(mission.steps):
        frame = first.get(index, result.frames[-1])
        walls = result.walls[frame.walls]
        spaces.append(table.free_space(step.x, step.y, step.yaw, frame.loaded, walls))
    return spaces
