# ARE_Eurobot — ROS 2 Differential-Drive Stack (Eurobot 2027)

Minimal, self-contained ROS 2 navigation stack for our Eurobot 2027 robot. No `ros2_control`, no `robot_localization`, no spawner chains — just **4 core nodes** with pure-Python logic separated from thin ROS wrappers.

- **Platform:** Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy
- **Robot:** 66 mm drive wheels 264 mm apart, four ball casters, a vacuum head on a lift, two side arms, Grail fork ([CAD and frames](cad/robot_base/README.md))
- **Motor controller:** Arduino Uno or STM32F407VG (same serial protocol)
- **Sensors:** 2x JGB37-520 Hall encoders, MPU6050 IMU, USB (UVC) camera (intrinsics pending calibration)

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
| `navigator_node` | `myrobot_control` | `/navigate_to_pose` action server: turn, drive, stop and verify, final turn (brakes before re-aligning, creeps if it stops off the point) |
| `mission_runner_node` | `myrobot_control` | Optional: runs named-waypoint YAML missions via `/navigate_to_pose` |

Other packages:
- `myrobot_interfaces` — `NavigateToPose.action`, `ResetPose.srv`, `Tag.msg`, `TagArray.msg`
- `myrobot_vision` — launches any camera listed in `config/cameras.yaml` (`/camera/image_raw`, `/camera/camera_info`) with its own calibration, and finds the ArUco tags of the table and the stones (`tag_detector_node`, `config/tags.yaml` → `/vision/tags`)
- `myrobot_description` — robot model made from the CAD: `robot_base_cad.xacro` (body, wheels, casters), `gripper_cad.xacro` (lift, vacuum head, side arms, Grail fork), camera frames (`camera.xacro`), STL meshes, RViz
- `myrobot_bringup` — single launch file (`real_robot.launch.py`), node config (`config/robot.yaml`), YAML missions
- `cad/robot_base/` — the final robot as a STEP file and a FreeCAD file, and the script that makes the robot model from it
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

Launch with a mission file:
```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_mission:=true mission_file:=/path/to/mission.yaml
```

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

All core logic (kinematics, serial parser, 2D EKF, speed profiler, navigation FSM, YAML mission loader, robot model against the settings) and STM32 firmware run offline. The navigation tests run the real logic on a simulated robot with motor lag and encoder quantisation:

```bash
bash tools/run_tests.sh
python3 tools/sim_nav.py            # navigator on the simulated robot, --lag to change motor lag
```

## Calibration & Tuning

See [tools/README.md](tools/README.md):
1. Motor PID/FF (`tools/tune_arduino_pid.py`)
2. Wheel radius & track (`tools/calibrate_kinematics.py`) → `src/myrobot_bringup/config/robot.yaml`
3. Navigator parameters (`tools/tune_navigation.py`) → `src/myrobot_control/config/navigator.yaml`
4. Camera (`tools/calibrate_camera.py`) → `src/myrobot_vision/config/calibration/`
