# ARE_Eurobot — ROS 2 Differential-Drive Stack (Eurobot 2027)

Minimal, self-contained ROS 2 navigation stack for our Eurobot 2027 robot. No `ros2_control`, no `robot_localization`, no spawner chains — just **4 core nodes** with pure-Python logic separated from thin ROS wrappers.

- **Platform:** Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy
- **Robot:** 66 mm drive wheels 264 mm apart, four ball casters, a vacuum head on a lift, two side arms, Grail fork ([CAD and frames](cad/robot_base/README.md))
- **Motor controller:** STM32F407VG with two BTS7960 drivers, wheels only (the older Arduino Uno firmware with one L298N speaks the same serial protocol)
- **Sensors:** 2x JGB37-520 Hall encoders, MPU6050 IMU, USB (UVC) camera (intrinsics pending calibration)

**Working on this repo?** Read [AGENTS.md](AGENTS.md) first. It has the team rules, for people and for AI agents.

## Runtime Nodes

```
                    /cmd_vel                  L:v,R:w (serial)
  navigator_node ───────────► base_node ───────────────────────► STM32 / Arduino
        ▲                         │                                     │
        │ /odom                   │ /wheel/odom                         │ /imu/data_raw
        │                         ▼                                     ▼
  localization_node ◄─────────────┴───────────────────────────── imu_node (MPU6050)
        ▲
        │ /pose_anchor (future ArUco anchors)
```

| Node | Package | Job |
| --- | --- | --- |
| `base_node` | `myrobot_hardware` | Serial to MCU (`/cmd_vel` → wheels, encoders → `/wheel/odom` + `/joint_states`) |
| `imu_node` | `myrobot_localization` | Calibrated MPU6050 I2C driver → `/imu/data_raw` |
| `localization_node` | `myrobot_localization` | 2D EKF (`/wheel/odom` + gyro Z + future `/pose_anchor`) → `/odom` + TF |
| `navigator_node` | `myrobot_control` | `/navigate_to_pose` action server: turn, drive, stop and check, final turn (turns and drives again if it was pushed or stopped off the point) |
| `mission_runner_node` | `myrobot_control` | Optional: runs named-waypoint YAML missions via `/navigate_to_pose`, and goes to touch a stone wall with `task: APPROACH_WALL` |

Other packages:
- `myrobot_interfaces` — `NavigateToPose.action`, `ResetPose.srv`, `MeasureWall.srv`
- `myrobot_vision` — launches any camera listed in `config/cameras.yaml` (`/camera/image_raw`, `/camera/camera_info`) with its own calibration, and measures the stones in front of the robot on demand (`vision_node` → `/vision/measure_wall`)
- `myrobot_description` — robot model made from the CAD: `robot_base_cad.xacro` (body, wheels, casters), `gripper_cad.xacro` (lift, vacuum head, side arms, Grail fork), camera frames (`camera.xacro`), STL meshes, RViz
- `myrobot_panel` — web page to plan missions, watch the robot and tune it ([how to use it](src/myrobot_panel/README.md))
- `myrobot_bringup` — single launch file (`real_robot.launch.py`), node config (`config/robot.yaml`), YAML missions
- `cad/robot_v4_low_base/` — the design of the final robot: STEP and FreeCAD files, print and laser files, parts list, build script
- `cad/robot_base/` — the script that makes the robot model from that design, and its frames and joints
- `tools/` — standalone calibration and tuning scripts

## Build & Run

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

Flash the motor controller first (see [firmware README](src/myrobot_hardware/firmware/README.md)).

Launch the 4 core nodes (no auto mission):
```bash
ros2 launch myrobot_bringup real_robot.launch.py
```

Launch for a match, where only the start cord makes the robot leave (see [Start of a match](#start-of-a-match)):
```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_mission:=true
```

To run another mission without the cord, add `mission_file:=/path/to/mission.yaml` and call it:
```bash
ros2 service call /mission/start std_srvs/srv/Trigger
```

Launch with the web page for planning and tuning (never in a match):
```bash
ros2 launch myrobot_bringup real_robot.launch.py mode:=tuning
```

The mission file is read again at each start. With `start: {x: 0.25, y: 1.0, yaw: 0.0}` at the top, the robot takes this as its position before it drives.

In this mode `/tuning/log` carries the measurements of the motor board and `/tuning/set` sends it new gains. Both are text, see the [STM32 README](src/myrobot_hardware/firmware/stm32f407_robot_control/README.md).

| At the top of the YAML file | Meaning |
| --- | --- |
| `start` | where the robot stands at the beginning |
| `team` | `yellow` or `blue`, used by the web page |
| `step_back` | distance driven back after gripping [m], only simulated for now |
| `home_by` | latest time to be home [s], only simulated for now |

### Start of a match

There is one strategy per colour: `missions/match_yellow.yaml` and `missions/match_blue.yaml`. Save them with these names from the web page, then run `colcon build`. Other files: `mission_yellow:=...` and `mission_blue:=...`.

1. Put the robot exactly on its start place, with the cord in, and launch. Do not move it until the gyro is ready.
2. Choose the colour, and change it as often as you like until the cord is pulled:
   ```bash
   ros2 param set /mission_runner_node team blue
   ```
3. Wait for `READY`, then pull the cord. The robot sets its position from `start` in the file and leaves.

The mission runner shows each step in its window and on `/mission/status`:

| Message | What to do |
| --- | --- |
| `WAITING:navigator`, `localization` or `encoders` | wait; if it stays, this part is not running |
| `WAITING:gyro` | keep the robot still. After 10 s it goes on without the gyro |
| `CHOOSE:yellow or blue` | choose the colour |
| `WAITING:mission <colour>: ...` | the file is missing, is wrong, is for the other colour or has no `start` |
| `WAITING:cord` | put the cord in |
| `READY:<colour>:<mission>` | pull the cord. `no gyro` at the end: it will drive with the wheels only |
| `FAILED:cord: ...` | the Pi cannot read the pin: check `python3-gpiozero`, `python3-lgpio` and the pin |

A cord that is missing, or pulled before `READY`, never starts the robot: put it in again first.

Wiring: a contact between GPIO 17 (pin 11 of the Raspberry Pi) and ground, closed while the cord is in. Another GPIO: `cord_pin` in `config/robot.yaml`.

### What a mission step can do

| In the YAML step | What the robot does |
| --- | --- |
| `yaw` | turns to this direction at the end |
| `hold: 1.0` | waits 1 s after arriving |
| `backward: true` | drives there in reverse |
| `speed: 0.1` | drives there at most this fast [m/s] |
| `task: APPROACH_WALL` | see below |

| Message on `/mission/status` | Meaning |
| --- | --- |
| `NEARLY_THERE:<step>` | almost at the goal: the next action can get ready, but the robot still moves |
| `BLOCKED:<step>` | something holds the robot: motors stopped, it tries again after 1 s, 3 times, then stops the mission |

`NEARLY_THERE` comes once for every drive, and an `APPROACH_WALL` step has up to three drives. A blocked drive that is tried again can send it again. How both are measured: [docs/navigator_fsm.md](docs/navigator_fsm.md).

The acceleration is `a_max` in `src/myrobot_control/config/navigator.yaml`. It is 0.4 m/s² and only tested in simulation. If the wheels slip or the load shakes, go back to 0.2. If it is calm, try 0.6. After a change, run `colcon build` and restart the launch.

### Approach a stone wall

Add `task: APPROACH_WALL` to a mission step and start with `launch_camera:=true` (the camera must be calibrated). Example: `missions/test_approach.yaml`. At the waypoint the robot:

1. stops and measures the wall with the camera
2. drives to 335 mm in front of the middle of the wall and faces it
3. measures again: at most 10 mm to the side and 2 degrees crooked
4. drives straight ahead at 0.05 m/s until the stones touch the gripper (160 mm)

| What happens | What the robot does |
| --- | --- |
| no wall, only a standing stone, stones more than 1 m away, or a wall turned more than 45 degrees | skips the wall |
| still not lined up at step 3 | skips the wall |
| wall skipped | also skips the next steps that have a `task` (they need the stones), up to the next `APPROACH_WALL` |
| camera cannot measure | stops the mission and says why on `/mission/status` |

- Plan the waypoint 0.4 to 0.8 m in front of the wall.
- A single goal can also set `v_max` and `pos_tol` in `NavigateToPose`; 0 keeps the navigator setting, and `v_max` never goes above it.
- For `missions/test_approach.yaml`, put the wall about 0.9 m in front of the robot.
- For now, make the approach the last step: gripping is not written yet, and turning while touching the wall would hit the stones.

Settings, under `mission_runner_node` in `config/robot.yaml`:

| Setting | Meaning |
| --- | --- |
| `standoff` | wheel axle to wall when lined up [m] |
| `reach` | wheel axle to wall when the stones touch the gripper [m] |
| `side_tol`, `yaw_tol` | sideways error [m] and angle error [rad] allowed before the last move |
| `max_distance` | stones farther away are ignored [m] |
| `max_yaw` | a wall turned more than this is skipped [rad] |
| `touch_speed` | speed of the last move [m/s] |
| `stop_tol` | how exactly the robot stops when lining up and touching [m] |

Look at the robot model and move its joints with sliders (no robot needed):
```bash
ros2 launch myrobot_description display.launch.py
```

Send a single goal manually:
```bash
ros2 action send_goal /navigate_to_pose myrobot_interfaces/action/NavigateToPose \
  "{target_pose: {x: 1.0, y: 0.0, theta: 0.0}}"
```

Reset pose (e.g. boot pose or corner re-zero):
```bash
ros2 service call /localization/reset_pose myrobot_interfaces/srv/ResetPose \
  "{x: 0.0, y: 0.0, yaw: 0.0}"
```

Camera only (to change or calibrate a camera, see [tools/README.md](tools/README.md)):
```bash
ros2 launch myrobot_vision camera.launch.py
# or add launch_camera:=true to the real_robot bringup above
```

## Unit Tests (No Robot / No ROS Required)

All core logic (kinematics, serial parser, 2D EKF, speed profiler, navigation FSM, YAML mission loader, wall approach, robot model against the settings) and STM32 firmware run offline. The navigation tests run the real logic on a simulated robot with motor lag and encoder quantisation:

```bash
bash tools/run_tests.sh
python3 tools/sim_nav.py            # navigator on the simulated robot, --lag to change motor lag
```

## Calibration & Tuning

See [tools/README.md](tools/README.md):
0. Wheel wiring, `ticks_per_rev` and speed (`tools/check_wheels.py`)
1. Motor PID/FF (`tools/tune_arduino_pid.py`)
2. Wheel radius & track (`tools/calibrate_kinematics.py`) → `src/myrobot_bringup/config/robot.yaml`
3. Navigator parameters (`tools/tune_navigation.py`) → `src/myrobot_control/config/navigator.yaml`
4. Camera (`tools/calibrate_camera.py`) → `src/myrobot_vision/config/calibration/`
