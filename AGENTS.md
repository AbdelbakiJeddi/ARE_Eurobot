# Working on this repo

For the team and their AI agents. The goal: everyone builds in the same direction and nobody breaks another person's work. How the robot works is in [README.md](README.md).

Work freely in your own area and on your own branch. No permission is needed for normal changes.

## The flow

1. Start from the newest `main`.
2. Make a branch: `feature/<area>-<what>` or `fix/<area>-<what>`.
3. Do one task on it.
4. Run `bash tools/run_tests.sh`. It needs `sudo apt install python3-numpy python3-yaml python3-serial python3-opencv`. Without OpenCV or pyserial, some tests are skipped.
5. Open a pull request: what changed, and whether it was tested by **tests**, **simulation** or **real robot**.
6. A teammate has a quick look, then merge.

Commit message: `Area: what changed`, for example `Vision: find the floor tags`.

## Where things go

| Area | Folders | Lead |
| --- | --- | --- |
| Wheels and firmware | `src/myrobot_hardware` | |
| Position | `src/myrobot_localization` | |
| Navigation and missions | `src/myrobot_control`, `src/myrobot_bringup` | |
| Vision | `src/myrobot_vision` | |
| CAD and robot model | `cad`, `src/myrobot_description` | |
| Web page | `src/myrobot_panel` | |
| Tools | `tools` | |

The lead is the person to ask about that area.

## Shared parts

Other areas use these. Change them when you need to: update every place in the same pull request and tell the team.

| What | Where |
| --- | --- |
| Serial messages, Pi to STM32 | `kinematics.py`, `robot.c`, `tuning.c`, Arduino firmware |
| Messages, services, actions, topic names | `src/myrobot_interfaces`, README |
| Wheel size, wheel distance, ticks per turn | `robot.yaml`, `kinematics.py`, `config.h`, `sim.py`, robot model |
| Mission file format | `mission.py`, `myrobot_panel/files.py`, README, `missions/` |

## Our direction

- Navigation and position run on the Raspberry Pi. The STM32 only controls the wheels.
- The Pi and the STM32 talk with plain text lines.
- The encoders stay on the motors.
- Routes are planned to avoid the boxes we placed. Boxes do not fall in unknown places.
- The STM32 has one code with two builds, tuning and match. A match runs no debug code.
- Keep it simple: handle the failures that are likely in a match.

Have a better idea? Talk about it with the team first.

## Code style

- Clear names, no comments. Explanations go in the README.
- Small changes that do the whole job.
- Logic in plain Python or C, thin ROS nodes, so that it can be tested without the robot.
- Metres, radians and seconds.
- Values to tune go in the YAML files or the firmware's `gains.h`.
- New logic comes with a test. New behaviour comes with a README update.

## Please don't

- Push directly to `main`, or force-push a shared branch.
- Remove the 0.5 s stop of the wheels.
- Let an agent flash a board or move the real robot with nobody beside it.
- Overwrite a teammate's unfinished work.
- Put passwords or personal data in the repo: it is public.
- Credit an AI in commits, pull requests or files.
