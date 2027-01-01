from __future__ import annotations

from functools import lru_cache
import heapq
import math
from typing import NamedTuple

import numpy as np

WIDTH, HEIGHT = 3.0, 2.0
STONE_LONG, STONE_WIDE = 0.32, 0.11
WALL_CENTRE = 0.216
STANDOFF = 0.53
HOME_SIDE = 0.25
STARTS = {"yellow": (0.25, 1.0, 0.0), "blue": (2.75, 1.0, math.pi)}
FLOOR_TAGS = ((0.6, 1.4), (0.6, 0.6), (2.4, 1.4), (2.4, 0.6))
CASTLES = (
    (0.25, 0.4, -90), (0.6793, 0.5707, -45), (0.85, 1.0, 0), (0.6793, 1.4292, 45), (0.25, 1.6, 90),
)
TOUCHING = 0.012
ROBOT_REACH = 0.32
WALL_REACH = 0.17
EDGE = 0.01
ROOM_SIDE = 0.195
ROOM_EMPTY = 0.262
ROOM_LOADED = 0.33
GRID = 0.05


class Wall(NamedTuple):
    x: float
    y: float
    yaw: float
    tag: str
    placed: bool = False

    @property
    def label(self) -> str:
        return f"wall {self.tag}, already placed" if self.placed else f"wall {self.tag}"


def _box(x0, x1, half):
    return ((x1, half), (x0, half), (x0, -half), (x1, -half))


def _rect(x0, x1, y0, y1):
    return ((x1, y1), (x0, y1), (x0, y0), (x1, y0))


BODY = (
    ((0.150, 0.119), (0.119, 0.150), (-0.119, 0.150), (-0.150, 0.119),
     (-0.150, -0.119), (-0.119, -0.150), (0.119, -0.150), (0.150, -0.119)),
    _box(0.032, 0.131, 0.1735),
    _box(0.100, 0.1655, 0.052),
    _box(-0.153, -0.149, 0.071),
)
ARMS = (_rect(0.102, 0.192, 0.153, 0.174), _rect(0.102, 0.192, -0.174, -0.153))
LOAD = _box(0.161, 0.271, 0.160)
SWING = tuple(
    tuple(
        (0.112 + 0.081 * math.cos(i * math.pi / 8), y + 0.081 * math.sin(i * math.pi / 8))
        for i in range(16)
    )
    for y in (0.163, -0.163)
)


def shape(loaded: bool):
    return BODY + ARMS + (LOAD,) if loaded else BODY


def stone_walls(team: str) -> tuple[Wall, ...]:
    walls = []
    for row, y in enumerate((0.055, 1.945)):
        for column in range(4):
            number = column + 1 + 6 * row
            walls.append((0.75 + 0.5 * column, y, 0.0, number))
    walls += [(1.5, 0.5, math.pi / 2, 5), (1.5, 1.5, math.pi / 2, 6)]
    if team == "blue":
        walls = [(WIDTH - x, y, yaw, number) for x, y, yaw, number in walls]
    return tuple(Wall(x, y, yaw, f"W{number}") for x, y, yaw, number in walls)


def place(polygon, x: float, y: float, yaw: float):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + u * c - v * s, y + u * s + v * c) for u, v in polygon]


@lru_cache(maxsize=256)
def wall_box(wall: Wall, smaller: float = 0.0):
    a, b = STONE_LONG / 2 - smaller, STONE_WIDE / 2 - smaller
    return place(_rect(-a, a, -b, b), wall.x, wall.y, wall.yaw)


def overlap(p, q) -> bool:
    for polygon in (p, q):
        ax, ay = polygon[-1]
        for bx, by in polygon:
            nx, ny = by - ay, ax - bx
            pp = [x * nx + y * ny for x, y in p]
            qq = [x * nx + y * ny for x, y in q]
            if max(pp) <= min(qq) or max(qq) <= min(pp):
                return False
            ax, ay = bx, by
    return True


def find_hit(x, y, yaw, loaded, walls, near=None, swing=False) -> tuple[str, str] | None:
    walls = [w for w in walls if math.hypot(w.x - x, w.y - y) < ROBOT_REACH + WALL_REACH]
    if not walls and min(x, WIDTH - x, y, HEIGHT - y) > ROBOT_REACH:
        return None
    parts = [place(p, x, y, yaw) for p in shape(loaded)]
    arms = [place(p, x, y, yaw) for p in SWING] if swing else []
    for u, v in (point for part in parts + arms for point in part):
        if not (-EDGE <= u <= WIDTH + EDGE and -EDGE <= v <= HEIGHT + EDGE):
            return "the table edge", ""
    for wall in walls:
        touching = wall == near
        box = wall_box(wall, TOUCHING if touching else 0.0)
        if any(overlap(p, box) for p in (parts if touching else parts + arms)):
            return wall.label, wall.tag
    return None


def _to_segment(point, a, b) -> float:
    (x, y), (ax, ay), (bx, by) = point, a, b
    dx, dy = bx - ax, by - ay
    k = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(x - ax - k * dx, y - ay - k * dy)


def _polygon_gap(p, q) -> float:
    if overlap(p, q):
        return 0.0
    return min(
        _to_segment(point, b[i - 1], b[i])
        for a, b in ((p, q), (q, p)) for point in a for i in range(len(b))
    )


def free_space(x, y, yaw, loaded, walls) -> tuple[float, str]:
    parts = [place(p, x, y, yaw) for p in shape(loaded)]
    best = (
        min(min(u, WIDTH - u, v, HEIGHT - v) for part in parts for u, v in part), "the table edge"
    )
    for wall in walls:
        if math.hypot(wall.x - x, wall.y - y) - 0.5 > best[0]:
            continue
        gap = min(_polygon_gap(part, wall_box(wall)) for part in parts)
        best = min(best, (gap, wall.label))
    return best


def _room(points, walls):
    x, y = points[..., 0], points[..., 1]
    room = np.minimum.reduce([x, WIDTH - x, y, HEIGHT - y])
    for wall in walls:
        c, s = math.cos(wall.yaw), math.sin(wall.yaw)
        u = np.abs((x - wall.x) * c + (y - wall.y) * s) - STONE_LONG / 2
        v = np.abs((y - wall.y) * c - (x - wall.x) * s) - STONE_WIDE / 2
        gap = np.hypot(np.maximum(u, 0), np.maximum(v, 0)) + np.minimum(np.maximum(u, v), 0)
        room = np.minimum(room, gap)
    return room


def find_way(start, goal, walls, loaded: bool) -> list[tuple[float, float]] | None:
    start, goal = np.array(start, float), np.array(goal, float)
    ends = [(p, min(ROOM_SIDE, float(_room(p, walls)) - 0.005)) for p in (start, goal)]

    def clear(p, q) -> bool:
        n = max(1, math.ceil(math.dist(p, q) / 0.015))
        points = p + (q - p) * np.linspace(0.0, 1.0, n + 1)[:, None]
        room = _room(points, walls)
        ok = room >= ROOM_SIDE
        for end, side in ends:
            ok |= (room >= side) & (np.hypot(*(points - end).T) < 0.2)
        return bool(ok.all())

    if clear(start, goal):
        return [tuple(goal.tolist())]

    columns, rows = round(WIDTH / GRID) + 1, round(HEIGHT / GRID) + 1
    grid = np.stack(np.meshgrid(np.arange(columns), np.arange(rows), indexing="ij"), -1) * GRID
    free = _room(grid, walls) >= (ROOM_LOADED if loaded else ROOM_EMPTY)

    def nodes_near(p):
        a, b = round(p[0] / GRID), round(p[1] / GRID)
        return [
            (i, j)
            for i in range(max(0, a - 6), min(columns, a + 7))
            for j in range(max(0, b - 6), min(rows, b + 7))
            if free[i, j] and clear(p, grid[i, j])
        ]

    last = set(nodes_near(goal))
    cost = {node: math.dist(start, grid[node]) for node in nodes_near(start)}
    before = {node: None for node in cost}
    queue = [(c + math.dist(grid[node], goal), node) for node, c in cost.items()]
    heapq.heapify(queue)
    done = set()
    end_cost, end_node = math.inf, None
    while queue:
        estimate, node = heapq.heappop(queue)
        if estimate >= end_cost:
            break
        if node in done:
            continue
        done.add(node)
        if node in last:
            total = cost[node] + math.dist(grid[node], goal)
            if total < end_cost:
                end_cost, end_node = total, node
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            other = node[0] + di, node[1] + dj
            if not (0 <= other[0] < columns and 0 <= other[1] < rows) or not free[other]:
                continue
            total = cost[node] + GRID * math.hypot(di, dj)
            if total < cost.get(other, math.inf):
                cost[other], before[other] = total, node
                heapq.heappush(queue, (total + math.dist(grid[other], goal), other))
    if end_node is None:
        return None

    line = [goal]
    while end_node is not None:
        line.append(grid[end_node])
        end_node = before[end_node]
    line.append(start)
    line.reverse()
    way, i = [], 0
    while i < len(line) - 1:
        j = len(line) - 1
        while j > i + 1 and not clear(line[i], line[j]):
            j -= 1
        way.append(tuple(line[j].tolist()))
        i = j
    return way
