#!/usr/bin/env python3
from __future__ import annotations

import argparse
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import traceback
from urllib.parse import parse_qs, urlsplit

PACKAGE = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path[:0] = [str(PACKAGE), str(PACKAGE.parent / "myrobot_control")]

from myrobot_panel import table
from myrobot_panel.files import (
    GAIN_LIMITS,
    NAV_LIMITS,
    PanelError,
    Project,
    check_gains,
    check_nav,
    find_project,
    mission_text,
    read_mission,
)
from myrobot_panel.robot import (
    DRIVE_TESTS,
    SimulatedRobot,
    measure_start_power,
    perfect_drive,
    wall_rows,
)
from myrobot_panel.simulate import (
    ON_THE_ROBOT,
    Result,
    SlowRobot,
    free_spaces,
    simulate,
    what_the_robot_can_do,
)

WEB_TYPES = {
    ".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8", ".jpg": "image/jpeg", ".woff2": "font/woff2",
}
MAX_BODY = 200_000
MAX_TEST_SPEED = 15.0


def result_data(result: Result) -> dict:
    return {
        "frames": [
            [round(f.t, 2), round(f.x, 4), round(f.y, 4), round(f.yaw, 4), f.state, f.step, f.loaded, f.walls]
            for f in result.frames
        ],
        "walls": [wall_rows(w) for w in result.walls],
        "legs": [vars(leg) for leg in result.legs],
        "way": result.way_home, "crash": result.crash, "failed": result.failed,
        "ok": result.ok, "home": result.home, "end": round(result.end, 2),
    }


class Panel:
    def __init__(self, project: Project, robot) -> None:
        self.project, self.robot = project, robot
        self._files = threading.Lock()

    def setup(self, _query) -> dict:
        return {
            "robot": self.robot.name,
            "shape": {"body": table.BODY, "arms": table.ARMS, "load": table.LOAD},
            "walls": {team: wall_rows(table.stone_walls(team)) for team in table.STARTS},
            "starts": table.STARTS, "castles": table.CASTLES, "floorTags": table.FLOOR_TAGS,
            "wallCentre": table.WALL_CENTRE, "standoff": table.STANDOFF,
            "onTheRobot": ON_THE_ROBOT, "missions": self.project.missions(),
            "nav": self.project.nav(), "navLimits": NAV_LIMITS,
            "gains": self.project.gains(), "gainLimits": GAIN_LIMITS,
        }

    def simulate(self, data) -> dict:
        mission = read_mission(data)
        config = self.project.nav_config()
        result = simulate(mission, config)
        return {
            **result_data(result), "gaps": free_spaces(mission, result),
            "text": mission_text(mission),
        }

    def slow_motors(self, data) -> dict:
        slow = simulate(read_mission(data), self.project.nav_config(), SlowRobot)
        return {"end": round(slow.end, 1) if slow.ok else None}

    def mission(self, query) -> dict:
        data = self.project.load_mission(query.get("name", ""))
        return {"mission": data, "text": mission_text(read_mission(data))}

    def save_mission(self, data) -> dict:
        with self._files:
            text = self.project.save_mission(
                data.get("name", ""), data.get("mission") or {}, data.get("overwrite") is True
            )
        return {"saved": text, "missions": self.project.missions()}

    def _use_saved_values(self) -> None:
        self.robot.set_nav(self.project.nav_config())
        if self.robot.status()["tuning"]:
            for side, gains in self.project.gains().items():
                self.robot.set_gains(side, gains)

    def start(self, data) -> dict:
        name = data.get("name", "")
        with self.robot.guard:
            mission = read_mission(self.project.load_mission(name))
            config = self.project.nav_config()
            simulated = isinstance(self.robot, SimulatedRobot)
            drives = mission if simulated else what_the_robot_can_do(mission)
            plan = simulate(drives, config, go_home=simulated)
            if plan.crash or (plan.failed and simulated):
                raise PanelError("This mission does not work in the simulation: repair it first")
            self._use_saved_values()
            self.robot.start(self.project.mission_path(name), mission, plan)
        return {}

    def stop(self, _data) -> dict:
        self.robot.stop()
        return {}

    def state(self, query) -> dict:
        self.robot.guard.page_is_open()
        seen = (int(query.get(key, "0")) for key in ("run", "seen"))
        return {**self.robot.status(), **self.robot.record.since(*seen)}

    def _wheel_values(self, data) -> tuple[str, dict]:
        side = data.get("side")
        if side not in ("L", "R"):
            raise PanelError("Choose the left or the right wheel")
        return side, check_gains(data.get("gains"))

    def wheel_test(self, data) -> dict:
        side, gains = self._wheel_values(data)
        speed = data.get("speed")
        if not isinstance(speed, (int, float)) or not 1.0 <= speed <= MAX_TEST_SPEED:
            raise PanelError(f"The speed must be between 1 and {MAX_TEST_SPEED:g} rad/s")
        with self.robot.guard:
            self.robot.set_gains(side, gains)
            return {"rows": self.robot.wheel_test(side, float(speed)), "speed": speed}

    def measure(self, data) -> dict:
        side, gains = self._wheel_values(data)
        with self.robot.guard:
            return measure_start_power(self.robot, side, gains)

    def drive_test(self, data) -> dict:
        name = data.get("test")
        if name not in DRIVE_TESTS:
            raise PanelError("Unknown test")
        config = replace(self.project.nav_config(), **check_nav(data.get("nav")))
        with self.robot.guard:
            self.robot.set_nav(config)
            rows, problem = self.robot.drive_test(name)
        return {
            "real": rows, "wanted": perfect_drive(DRIVE_TESTS[name][0], config), "problem": problem,
        }

    def save_gains(self, data) -> dict:
        with self._files:
            self.project.save_gains(data)
        return {"gains": self.project.gains()}

    def save_nav(self, data) -> dict:
        with self._files:
            self.project.save_nav(data)
        return {"nav": self.project.nav()}

    def wall(self, _query) -> dict:
        return {"wall": self.robot.wall()}


GET = {"setup", "mission", "state", "wall"}
POST = {
    "simulate", "slow_motors", "save_mission", "start", "stop", "wheel_test", "measure", "drive_test",
    "save_gains", "save_nav",
}


class Handler(BaseHTTPRequestHandler):
    panel: Panel
    web: Path
    timeout = 30

    def log_message(self, *_args) -> None:
        pass

    def _send(self, code: int, body: bytes, kind: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def _answer(self, action, argument) -> None:
        try:
            code, data = 200, action(argument)
        except PanelError as error:
            code, data = 409, {"error": str(error)}
        except Exception:
            traceback.print_exc()
            code, data = 500, {"error": "Something went wrong in the page server, see its window"}
        self._send(code, json.dumps(data, separators=(",", ":")).encode(), "application/json")

    def do_GET(self) -> None:
        url = urlsplit(self.path)
        if url.path == "/api/picture":
            picture = self.panel.robot.picture()
            if picture is None:
                return self._send(404, b"", "text/plain")
            return self._send(200, picture, "image/jpeg")
        if url.path.startswith("/api/") and url.path[5:] in GET:
            query = {key: values[0] for key, values in parse_qs(url.query).items()}
            return self._answer(getattr(self.panel, url.path[5:]), query)
        path = self.web / ("index.html" if url.path == "/" else url.path.lstrip("/"))
        if path.parent != self.web or path.suffix not in WEB_TYPES or not path.is_file():
            return self._send(404, b"Not found", "text/plain")
        self._send(200, path.read_bytes(), WEB_TYPES[path.suffix])

    def do_POST(self) -> None:
        name = urlsplit(self.path).path.removeprefix("/api/")
        kind = self.headers.get("Content-Type", "").split(";")[0]
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            length = -1
        if name not in POST or kind != "application/json" or not 0 <= length <= MAX_BODY:
            self.close_connection = True
            return self._send(400, b"{}", "application/json")
        try:
            data = json.loads(self.rfile.read(length))
        except ValueError:
            data = None
        if not isinstance(data, dict):
            return self._send(400, b"{}", "application/json")
        self._answer(getattr(self.panel, name), data)


def make_server(panel: Panel, web: Path, host: str, port: int) -> ThreadingHTTPServer:
    handler = type("PanelHandler", (Handler,), {"panel": panel, "web": Path(web).resolve()})
    server = ThreadingHTTPServer((host, port), handler)
    server.daemon_threads = True
    return server


def main() -> None:
    parser = argparse.ArgumentParser(description="Robot panel with a simulated robot")
    parser.add_argument("--project", type=Path)
    parser.add_argument("--port", type=int, default=8080)
    options = parser.parse_args()
    try:
        project = Project(options.project or find_project(PACKAGE, Path.cwd()))
        robot = SimulatedRobot(project.gains(), project.nav_config())
        server = make_server(Panel(project, robot), PACKAGE / "web", "127.0.0.1", options.port)
    except (PanelError, OSError) as error:
        sys.exit(str(error))
    print(f"Robot panel: http://localhost:{options.port}  (simulated robot, Ctrl+C stops it)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
