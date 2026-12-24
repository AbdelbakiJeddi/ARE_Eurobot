#!/usr/bin/env python3
"""Runs the real navigator on the offline robot model, one line per scenario."""

import argparse
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src" / "myrobot_control"))

from myrobot_control.fsm import NavConfig, NavFSM
from myrobot_control.sim import SCENARIOS, SimRobot, run_goal


def main() -> None:
    parser = argparse.ArgumentParser(description="Offline navigator simulation.")
    parser.add_argument("--lag", type=float, default=0.12, help="motor lag in seconds")
    parser.add_argument("--v-max", type=float, default=NavConfig().v_max)
    parser.add_argument("--a-max", type=float, default=NavConfig().a_max)
    args = parser.parse_args()

    config = NavConfig(v_max=args.v_max, a_max=args.a_max)
    arrived = 0
    print(f"motor lag {args.lag:.2f} s, v_max {args.v_max:.2f} m/s, a_max {args.a_max:.2f} m/s^2")
    for name, (start, goal, kick) in SCENARIOS.items():
        res = run_goal(NavFSM(config), SimRobot(lag=args.lag), goal, heading_kick=kick, start=start)
        arrived += res.arrived
        print(
            f"{name:<13} {res.time:6.2f} s  {res.status.name:<9}"
            f"  position error {res.position_error * 1000:5.1f} mm"
            f"  heading error {math.degrees(res.yaw_error):5.1f} deg  {res.message}"
        )
    print(f"arrived: {arrived}/{len(SCENARIOS)}")


if __name__ == "__main__":
    main()
