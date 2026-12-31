"""YAML mission loader with named points and optional task slots."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import yaml


@dataclass(frozen=True)
class MissionStep:
    name: str
    x: float
    y: float
    yaw: float
    hold: float = 0.0
    task: str | None = None
    backward: bool = False


@dataclass(frozen=True)
class Mission:
    name: str
    steps: list[MissionStep]
    points: dict[str, tuple[float, float]]


def _finite_float(value, field_name: str) -> float:
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Field '{field_name}' must be a number, got {value!r}") from exc
    if not math.isfinite(num):
        raise ValueError(f"Field '{field_name}' must be finite, got {value!r}")
    return num


def load_mission_from_dict(data: dict) -> Mission:
    if not isinstance(data, dict):
        raise ValueError("Mission YAML root must be a mapping")

    mission_name = str(data.get("mission", "unnamed"))

    raw_points = data.get("points") or {}
    if not isinstance(raw_points, dict):
        raise ValueError("'points' must be a mapping of name -> {x, y}")

    points: dict[str, tuple[float, float]] = {}
    for pt_name, coords in raw_points.items():
        if not isinstance(coords, dict) or "x" not in coords or "y" not in coords:
            raise ValueError(f"Point '{pt_name}' must be a mapping with 'x' and 'y'")
        points[str(pt_name)] = (
            _finite_float(coords["x"], f"points.{pt_name}.x"),
            _finite_float(coords["y"], f"points.{pt_name}.y"),
        )

    raw_steps = data.get("steps")
    if not isinstance(raw_steps, list) or len(raw_steps) == 0:
        raise ValueError("'steps' must be a non-empty list")

    steps: list[MissionStep] = []
    for idx, item in enumerate(raw_steps):
        if not isinstance(item, dict):
            raise ValueError(f"Step {idx} must be a mapping")

        if "goto" in item:
            ref = str(item["goto"])
            if ref not in points:
                raise ValueError(f"Step {idx} references unknown point '{ref}'")
            x, y = points[ref]
            step_name = str(item.get("name", ref))
        elif "x" in item and "y" in item:
            x = _finite_float(item["x"], f"steps[{idx}].x")
            y = _finite_float(item["y"], f"steps[{idx}].y")
            step_name = str(item.get("name", f"wp_{idx + 1}"))
        else:
            raise ValueError(
                f"Step {idx} must specify either 'goto: <point>' or inline 'x' and 'y'"
            )

        yaw = _finite_float(item.get("yaw", 0.0), f"steps[{idx}].yaw")
        hold = _finite_float(item.get("hold", 0.0), f"steps[{idx}].hold")
        if hold < 0.0:
            raise ValueError(f"Step {idx} hold must be >= 0, got {hold}")

        backward = item.get("backward", False)
        if not isinstance(backward, bool):
            raise ValueError(f"Step {idx} backward must be true or false, got {backward!r}")

        raw_task = item.get("task")
        task = str(raw_task) if raw_task is not None else None

        steps.append(
            MissionStep(
                name=step_name, x=x, y=y, yaw=yaw, hold=hold, task=task, backward=backward
            )
        )

    return Mission(name=mission_name, steps=steps, points=points)


def load_mission_file(path: str | Path) -> Mission:
    file_path = Path(path)
    with file_path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    return load_mission_from_dict(data)
