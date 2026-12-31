from __future__ import annotations

from dataclasses import dataclass
import math
from typing import NamedTuple


@dataclass(frozen=True)
class ApproachConfig:
    standoff: float = 0.335
    reach: float = 0.160
    side_tol: float = 0.010
    yaw_tol: float = 0.035
    max_distance: float = 1.0
    max_yaw: float = 0.785
    touch_speed: float = 0.05
    stop_tol: float = 0.005


class Move(NamedTuple):
    x: float
    y: float
    yaw: float
    v_max: float
    pos_tol: float


class SkipWall(Exception):
    pass


def _to_odom(pose, x: float, y: float) -> tuple[float, float]:
    px, py, yaw = pose
    return px + x * math.cos(yaw) - y * math.sin(yaw), py + x * math.sin(yaw) + y * math.cos(yaw)


def _check_seen(wall, config: ApproachConfig) -> None:
    if wall.stones == 0:
        raise SkipWall("only a standing stone" if wall.standing else "no wall seen")
    distance = math.hypot(wall.x, wall.y)
    if distance > config.max_distance:
        raise SkipWall(f"nearest stones are {distance:.2f} m away")


def line_up(pose, wall, config: ApproachConfig) -> Move:
    _check_seen(wall, config)
    if abs(wall.yaw) > config.max_yaw:
        raise SkipWall(f"wall is turned {math.degrees(wall.yaw):.0f} deg")
    x, y = _to_odom(
        pose,
        wall.x - config.standoff * math.cos(wall.yaw),
        wall.y - config.standoff * math.sin(wall.yaw),
    )
    return Move(x, y, pose[2] + wall.yaw, 0.0, config.stop_tol)


def touch(pose, wall, config: ApproachConfig) -> Move:
    _check_seen(wall, config)
    if abs(wall.y) > config.side_tol or abs(wall.yaw) > config.yaw_tol:
        raise SkipWall(
            f"not lined up: {wall.y * 1000:.0f} mm sideways, {math.degrees(wall.yaw):.1f} deg"
        )
    x, y = _to_odom(pose, max(0.0, wall.x - config.reach), 0.0)
    return Move(x, y, pose[2], config.touch_speed, config.stop_tol)
