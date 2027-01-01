from __future__ import annotations

from dataclasses import fields
import json
import os
from pathlib import Path
import re

from myrobot_control.fsm import NavConfig
from myrobot_control.mission import Mission, load_mission_from_dict
import yaml

from myrobot_panel.simulate import TASKS

MISSIONS = "src/myrobot_bringup/missions"
NAVIGATOR = "src/myrobot_control/config/navigator.yaml"
GAINS = "src/myrobot_hardware/firmware/stm32f407_robot_control/Core/Inc/gains.h"

GAIN_LIMITS = {"ks": (0.0, 60.0), "kv": (0.0, 12.0), "kp": (0.0, 40.0), "ki": (0.0, 80.0), "kd": (0.0, 5.0)}
NAV_LIMITS = {"kp_turn": (1.0, 6.0), "v_max": (0.1, 0.6), "a_max": (0.1, 0.8), "kp_drive": (1.0, 6.0)}
MAX_STEPS = 60
NAME = re.compile(r"[a-z0-9][a-z0-9_-]{0,39}")


class PanelError(Exception):
    pass


def find_project(*starts: Path) -> Path:
    for start in starts:
        for folder in (start, *start.parents):
            if (folder / NAVIGATOR).is_file():
                return folder
    raise PanelError("Project folder not found. Give it with --project (ROS: project_dir:=...).")


def _write(path: Path, text: str) -> None:
    temporary = path.with_name(path.name + ".new")
    temporary.write_text(text, encoding="utf-8")
    os.replace(temporary, path)


def _checked(values: dict, limits: dict) -> dict:
    if not isinstance(values, dict) or set(values) - set(limits):
        raise PanelError("Unknown value")
    out = {}
    for name, value in values.items():
        low, high = limits[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
            raise PanelError(f"{name} must be between {low:g} and {high:g}")
        out[name] = float(value)
    return out


def check_gains(values: dict) -> dict:
    gains = _checked(values, GAIN_LIMITS)
    if set(gains) != set(GAIN_LIMITS):
        raise PanelError("All five wheel values are needed")
    return gains


def check_nav(values: dict) -> dict:
    return _checked(values, NAV_LIMITS)


def read_mission(data) -> Mission:
    try:
        mission = load_mission_from_dict(data)
    except (ValueError, TypeError) as error:
        raise PanelError(str(error)) from error
    if mission.start is None:
        raise PanelError("This mission has no start position")
    if len(mission.steps) > MAX_STEPS:
        raise PanelError(f"At most {MAX_STEPS} waypoints")
    for step in mission.steps:
        if step.task is not None and step.task not in TASKS:
            raise PanelError(f"Unknown action {step.task}")
        if not (0.0 <= step.x <= 3.0 and 0.0 <= step.y <= 2.0):
            raise PanelError(f"'{step.name}' is not on the table")
        if step.hold > 100.0:
            raise PanelError(f"'{step.name}' waits too long")
    return mission


def _number(value: float) -> str:
    return repr(round(float(value), 4))


def mission_text(mission: Mission) -> str:
    x, y, yaw = (_number(v) for v in mission.start)
    lines = [
        f"mission: {json.dumps(mission.name, ensure_ascii=False)}",
        f"team: {mission.team}",
        f"start: {{x: {x}, y: {y}, yaw: {yaw}}}",
        f"step_back: {_number(mission.step_back)}",
        f"home_by: {_number(mission.home_by)}",
        "steps:",
    ]
    for step in mission.steps:
        parts = [
            f"name: {json.dumps(step.name, ensure_ascii=False)}",
            f"x: {_number(step.x)}", f"y: {_number(step.y)}", f"yaw: {_number(step.yaw)}",
        ]
        if step.backward:
            parts.append("backward: true")
        if step.speed:
            parts.append(f"speed: {_number(step.speed)}")
        if step.hold:
            parts.append(f"hold: {_number(step.hold)}")
        if step.task:
            parts.append(f"task: {step.task}")
        lines.append(f"  - {{{', '.join(parts)}}}")
    return "\n".join(lines) + "\n"


class Project:
    def __init__(self, folder: Path) -> None:
        self.folder = Path(folder)
        for name in (MISSIONS, NAVIGATOR, GAINS):
            if not (self.folder / name).exists():
                raise PanelError(f"{self.folder / name} is missing")

    def mission_path(self, name: str) -> Path:
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise PanelError("Use only small letters, numbers, - and _ in the name")
        return self.folder / MISSIONS / f"{name}.yaml"

    def missions(self) -> list[str]:
        names = []
        for path in sorted((self.folder / MISSIONS).glob("*.yaml")):
            try:
                self.load_mission(path.stem)
            except PanelError:
                continue
            names.append(path.stem)
        return names

    def load_mission(self, name: str) -> dict:
        path = self.mission_path(name)
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, UnicodeError, yaml.YAMLError) as error:
            raise PanelError(f"Cannot read {path.name}") from error
        read_mission(data)
        return data

    def save_mission(self, name: str, data: dict, overwrite: bool) -> str:
        path = self.mission_path(name)
        text = mission_text(read_mission({**data, "mission": name}))
        if path.exists() and not overwrite:
            return ""
        _write(path, text)
        return text

    def nav_config(self) -> NavConfig:
        data = yaml.safe_load((self.folder / NAVIGATOR).read_text(encoding="utf-8"))
        values = data["navigator_node"]["ros__parameters"]
        return NavConfig(**{f.name: values[f.name] for f in fields(NavConfig) if f.name in values})

    def nav(self) -> dict:
        config = self.nav_config()
        return {name: getattr(config, name) for name in NAV_LIMITS}

    def save_nav(self, values: dict) -> None:
        path = self.folder / NAVIGATOR
        text = path.read_text(encoding="utf-8")
        for name, value in check_nav(values).items():
            text, count = re.subn(
                rf"(?m)^(\s+{name}:\s*)[^\s#]+", lambda m: m[1] + _number(value), text
            )
            if count != 1:
                raise PanelError(f"{name} not found in navigator.yaml")
        _write(path, text)

    def gains(self) -> dict:
        text = (self.folder / GAINS).read_text(encoding="utf-8")
        found = dict(re.findall(r"(?m)^#define\s+(K[SVPID]_[LR])\s+([0-9.]+)f?\s*$", text))
        try:
            return {
                side: {name: float(found[f"{name.upper()}_{side}"]) for name in GAIN_LIMITS}
                for side in "LR"
            }
        except KeyError as error:
            raise PanelError(f"{error.args[0]} not found in gains.h") from error

    def save_gains(self, gains: dict) -> None:
        path = self.folder / GAINS
        text = path.read_text(encoding="utf-8")
        for side in "LR":
            for name, value in check_gains(gains.get(side, {})).items():
                key = f"{name.upper()}_{side}"
                text, count = re.subn(
                    rf"(?m)^(#define\s+{key}\s+)\S+", lambda m: f"{m[1]}{_number(value)}f", text
                )
                if count != 1:
                    raise PanelError(f"{key} not found in gains.h")
        _write(path, text)
