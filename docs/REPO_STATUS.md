# ARE_Eurobot — repository status & overview

> **Snapshot:** 24 December 2026, 07:00 CET, from the local clone `/home/old-hp/Abok/Eurobot/ARE_Eurobot`
> **Remote:** `origin` → https://github.com/AbdelbakiJeddi/ARE_Eurobot.git
> **Basis:** `git status`, local refs, branch ancestry/diffs, live `git ls-remote --heads origin` (values matched local `origin/*` refs; no `git fetch` was run), and offline tests.
> Items marked *Assessment* are a reading of dates and ancestry — git itself records no "deprecated" flag.

## 1. What the repository is

| | |
| --- | --- |
| Purpose | ROS 2 workspace for the team's Eurobot robot (working-tree README: Eurobot 2027) |
| Platform | Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy |
| Motor controller | Arduino Uno or STM32F407VGTx, same serial protocol, firmware in the repo |
| Sensors | 2 × JGB37-520 gear motors with Hall encoders, MPU6050 IMU, USB (UVC) camera (intrinsics pending calibration) |
| Architecture (working tree) | Minimal pure-Python stack: 4 core nodes + optional mission runner + USB camera package; no `ros2_control`, no `robot_localization`, no Nav2 |
| History | Single author, AbdelbakiJeddi · 53 commits on the active branch since `bdf0852` 2026-05-27 ("Initial commit") · 27 commits on `main` · no tags · no stashes |

## 2. Repository map (current working tree)

| Path | What it holds |
| --- | --- |
| `src/` | 7 ROS 2 packages (table below) |
| `cad/robot_base/` | Parametric FreeCAD robot base: `build_robot_base.py`, `robot_base.FCStd`, STEP/STL/DXF parts, renders, `robot_base_assembly.step`; it generates the URDF meshes |
| `tools/` | Standalone calibration/tuning scripts and offline tests: `tune_arduino_pid.py`, `calibrate_kinematics.py`, `tune_navigation.py`, `odom_logger.py`, `sim_nav.py`, `run_tests.sh`, plus new/uncommitted `calibrate_camera.py` |
| `docs/` | `GENERAL_RULES.md`, `NEW_TASK_TEMPLATE.md`, `TASK_DONE_TEMPLATE.md`, `navigator_fsm.md`, `rpi5-wifi-setup.md`, and this status file (`REPO_STATUS.md`, untracked) |
| `tasks/` | 26 task cards from `main`: mechanics 2, navigation 5, onboarding 11, simulation 5, vision 3 (retained in the merge) |
| `HARDWARE_TASKS.md` | Ordered checklist for work on the physical robot — updated for the camera step; nothing has been run on hardware yet |
| `README.md`, `TODO.md` | Stack overview and task list |

### Packages and runtime nodes

| Package | Responsibility (working tree) |
| --- | --- |
| `myrobot_hardware` | `base_node`: serial ⇄ `/cmd_vel`, `/wheel/odom`, `/joint_states`; `kinematics.py`; firmware in `firmware/` (Arduino `robot_control/robot_control.ino`, `pid_tune/pid_tune.ino`, STM32F407 `stm32f407_robot_control/`) |
| `myrobot_localization` | `imu_node` (MPU6050 → `/imu/data_raw`), `localization_node` (2D EKF: wheel odometry + gyro Z → `/odom` + TF, `/pose_anchor` hook), `fusion.py` |
| `myrobot_control` | `navigator_node` (`/navigate_to_pose` action: ALIGN → DRIVE → BRAKE → SETTLE → CREEP → ORIENT), `mission_runner_node` (YAML missions), `profile.py`, `fsm.py`, `sim.py` |
| `myrobot_vision` | **New/uncommitted:** USB camera launch via `v4l2_camera` (`/camera/image_raw`, `/camera/camera_info`), `config/camera.yaml`, calibration tests. No ArUco node yet |
| `myrobot_interfaces` | `NavigateToPose.action`, `ResetPose.srv` |
| `myrobot_description` | CAD-generated URDF (`robot_base_cad.xacro`), STL meshes, RViz; new/uncommitted `camera.xacro` frames (`camera_link` → `camera_optical_frame`) with placeholder mount pose |
| `myrobot_bringup` | Single launch entry point `real_robot.launch.py` (new `launch_camera:=false` option), `config/robot.yaml`, `missions/test_square.yaml` |

Runtime flow (working-tree README):

```
                 /cmd_vel                L:v,R:w (serial)
  navigator_node ─────────► base_node ─────────────────────► STM32 / Arduino
       ▲                       │                                    │
       │ /odom                 │ /wheel/odom                        │ /imu/data_raw
       │                       ▼                                    ▼
  localization_node ◄──────────┴─────────────────────────── imu_node (MPU6050)
       ▲
       │ /pose_anchor (future ArUco anchors; hook already exists)
```

The camera launch publishes `/camera/image_raw` + `/camera/camera_info`; the ArUco anchor node that will consume them and publish `/pose_anchor` is the next vision step.

| Task | Command |
| --- | --- |
| Build | `colcon build` (after `source /opt/ros/jazzy/setup.bash` and `rosdep install`) |
| Run | `ros2 launch myrobot_bringup real_robot.launch.py` (add `launch_camera:=true` for the camera) |
| Offline tests | `bash tools/run_tests.sh` — 36 Python unit tests + STM32 firmware host checks, all pass |
| Offline simulator | `python3 tools/sim_nav.py` — 6/6 scenarios reach target |

## 3. Git status right now

- **Local branches:** `main`, `feature/real/simple_nav`. **HEAD is on `main`.**
- **`feature/real/simple_nav` is committed and pushed** at `413e1f2` (2026-12-23); local and `origin` agree.
- **Merge of `feature/real/simple_nav` (`413e1f2`) into `main` is committed locally as `28d1c48`** (2026-12-24, `--no-ff`, parents `d9288a0` + `413e1f2`):
  - Conflicts were fixed (`README.md` was the only conflicted file; `git ls-files -u` is empty).
  - Against the previous `main` (`d9288a0`): 173 files changed (+124,196 / −10,098) — 116 added, 39 deleted, 18 modified.
  - It replaces the old stack with the 4-node stack and keeps `main`'s `docs/GENERAL_RULES.md`, the two task templates and all 26 `tasks/` files (the earlier proposal to drop onboarding/navigation cards has not been applied).
  - **Not pushed:** local `main` is 32 commits ahead of `origin/main` (still `d9288a0`); `git push origin main` failed on this machine because HTTPS credentials are unavailable.
- **Camera/vision work is uncommitted on top of the committed merge** (not on `feature/real/simple_nav` yet):
  - 7 tracked files modified unstaged (+91 / −7): `README.md`, `TODO.md`, `HARDWARE_TASKS.md`, `tools/README.md`, `src/myrobot_bringup/launch/real_robot.launch.py`, `src/myrobot_bringup/package.xml`, `src/myrobot_description/urdf/robot/my_robot.urdf.xacro`.
  - 7 untracked source files: `src/myrobot_vision/{package.xml,CMakeLists.txt,config/camera.yaml,launch/camera.launch.py,test/test_camera_calibration.py}`, `src/myrobot_description/urdf/robot/camera.xacro`, `tools/calibrate_camera.py` — plus this untracked `docs/REPO_STATUS.md`.
  - Ignored artifacts are also on disk (`__pycache__/`, a FreeCAD `.FCBak`).
- No stashes, no tags.

## 4. Branch inventory

| Branch (remote) | Tip | Last content commit | vs `main` (+ ahead / − behind commits) | State |
| --- | --- | --- | ---: | --- |
| `main` | `28d1c48` | 2026-12-24 | — | Default; merge of active branch committed locally; **not pushed** (32 ahead of `origin/main`) |
| `feature/real/simple_nav` | `413e1f2` | 2026-12-23 | +0 / −6 | **Active**; pushed to `origin`, contained in merged `main`; hardware work goes here |
| `feature/real/nav_studio` | `93b67f8` | 2026-10-19 | +19 / −5 | Unmerged side work (5 ahead / 17 behind active branch); UI targets the old `ros2_control` stack |
| `feature/computer_vision` | `5a58c88` | 2026-09-18 | +12 / −24 | Stale — Nav2 line, left untouched |
| `feature/nav2` | `39f350a` | 2026-09-15 | +10 / −24 | Stale — Nav2 line, left untouched |
| `feature/sim/simple_nav` | `bd51db4` | 2026-06-03 | +13 / −26 | Stale — June Gazebo simulation, left untouched |

Only `main` and `feature/real/simple_nav` exist as local branches; the other four are remote-only (`origin/*`). Remote tips matched `git ls-remote --heads origin` on 2026-12-24.

Relationships:

- `feature/computer_vision` sits on `feature/nav2` (+2 commits).
- `feature/real/nav_studio` branched from `feature/real/simple_nav` at `3064579`.
- `feature/sim/simple_nav` branched from the initial commit `bdf0852`.
- The same 2026-12-03 `chore(gitignore)` commit appears on four branch tips; tip dates are misleading — use "last content commit".
- `main` now contains `feature/real/simple_nav` through merge `28d1c48`; it has 6 commits not in the active branch (5 older `main`-only commits plus the merge commit itself — the two README commits, merge `1345ba7`, "Added Tasks" `148389b`, `.gitignore` fix `d9288a0`, and `28d1c48`).

### 4.1 Branch decisions (*Assessment*)

| Branch | Status |
| --- | --- |
| `feature/real/simple_nav` | **Keep active** — all hardware/vision work belongs here |
| `feature/sim/simple_nav`, `feature/nav2`, `feature/computer_vision` | **Leave untouched** — decision of 2026-12-23; do not delete/merge/rewrite the simulation branches |
| `feature/real/nav_studio` | **Open decision** — recommendation: park it (targets the removed stack) |
| `main` | Merge committed locally (`28d1c48`); push to `origin/main` still pending (credentials) |

## 5. What changed since the 23 December snapshot

### 5.1 Commits added to `feature/real/simple_nav` (7)

| Commit | Subject |
| --- | --- |
| `834a574` | feat(cad): rebuild robot base model and regenerate URDF meshes |
| `9fc493a` | refactor(stack): replace ros2_control/EKF stack with a 4-node pure-Python stack |
| `61d020b` | feat(tools): add tuning and calibration scripts, offline tests and navigator simulator |
| `97ad298` | docs: document the 4-node stack, hardware checklist and navigator FSM |
| `9166c5f` | chore: remove old-stack leftovers |
| `9066866` | docs: fix stale references left over from the old stack |
| `413e1f2` | docs: add Raspberry Pi 5 headless WiFi setup guide |

All seven are dated 2026-12-23. The branch now has 176 files changed vs its merge-base with `main` (+124,197 / −10,241).

### 5.2 Reorganisation executed

- Removed dead files: Nav2 RViz config, duplicate `control.launch.py` / `localization.launch.py`, old renders, and old-stack leftovers; updated package install lists and fixed stale text.
- Copied `rpi5-wifi-setup.md` from `feature/nav2` into `docs/`.
- Removed the old `docs/REPO_STATUS.md`; this file recreates it as an updated snapshot (untracked).
- Pushed `feature/real/simple_nav`; merged it into `main` locally as `28d1c48` (push to `origin/main` not done — no HTTPS credentials).

### 5.3 Vision / camera work added (24 December, uncommitted)

- Added `myrobot_vision` package: `v4l2_camera` launch in namespace `camera`, `camera.yaml`, intrinsic calibration tool `tools/calibrate_camera.py` (headless auto capture, YAML output for `camera_info_manager`), and 6 camera tests.
- Added `camera.xacro` frames and `launch_camera:=false` option to `real_robot.launch.py`.
- Updated `HARDWARE_TASKS.md` §5, `TODO.md` §3, `README.md` and `tools/README.md`.
- Offline verification passes (36 unit tests + STM32 host checks, simulator 6/6).
- **Not done yet:** calibration on the real camera (no `camera_calibration.yaml` yet), measured camera extrinsics (placeholder mount pose), ArUco detector/pose and `/pose_anchor` publisher, any build/run on the Pi (no ROS 2/colcon on this dev machine), and anything on physical hardware.

## 6. Health notes and next steps

1. **Push `main`:** the merge is committed locally (`28d1c48`); push once GitHub credentials are available (`git push origin main`, 32 commits ahead of `origin/main`). Before the next merge, decide whether the old-stack `tasks/onboarding` and `tasks/navigation` cards should be dropped or kept; all 26 are still present.
2. **Commit the camera/vision work on `feature/real/simple_nav`** (per branch rules) — currently it lives uncommitted in the `main` working tree. Do not mix it into a `main` commit by accident.
3. **Run the camera calibration and vision steps in order:** `tools/calibrate_camera.py` on the Pi → install `camera_calibration.yaml` → measure camera mount pose into `camera.xacro` → add ArUco anchor node publishing `/pose_anchor` → drift correction. Follow `HARDWARE_TASKS.md` §5 and `TODO.md` §3.
4. **Hardware status:** nothing has been built or run on the physical robot yet; all checks here are offline.
5. **Other open decisions:** park/drop `feature/real/nav_studio`; leave the three simulation branches untouched; no tags exist yet (tag once hardware checklist is done).

### Related CAD (outside this git repository)

`/home/old-hp/Abok/Eurobot/ENSI_robot_v4_CAD` is the working robot CAD (`ENSI_robot_v3_CAD` stays untouched).

- Print plates 1 and 3 and both PAMI plates are ready to slice/print.
- `print/robot_plate_2_PETG.3mf` still contains 6 obsolete v3 carrier objects (2 × `Carrier bar`, 4 × `Carrier crank`); delete them in the slicer before printing.
- v4 has no camera mount or side grippers yet (still prompt-only in `PROMPT_FRONT_HEAD.md`); the front-panel notch is noted as too narrow for wrist rotation at lift 105.
- No physical build or hardware validation has been done.

---

*Method: `git status`, `git diff --cached --shortstat`, `git ls-files --others --exclude-standard`, `git log --all --graph`, `git rev-list --left-right --count`, `git merge-base`, `git ls-remote --heads origin`, `bash tools/run_tests.sh`, `python3 tools/sim_nav.py`.*
