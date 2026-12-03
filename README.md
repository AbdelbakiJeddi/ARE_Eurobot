# myrobot — Eurobot 2026 differential-drive robot

ROS 2 workspace for our Eurobot 2026 robot: hardware interface, motor firmware, localization and a simple waypoint navigator.

- **Platform:** Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy
- **Motor controller:** Arduino Uno or STM32F407 (same serial protocol)
- **Sensors:** 2x JGB37-520 Hall encoders, MPU6050 IMU

## Branches

| Branch | Content | Status |
| --- | --- | --- |
| `main` | Stable base, task list (`tasks/`) | Behind all feature branches |
| `feature/real/simple_nav` | **Real robot**: simple navigator, tuning tools, CAD base, STM32 firmware | Active, this README |
| `feature/real/nav_studio` | Real robot + `nav_studio` web UI (pose setting, telemetry) | Forked from `simple_nav` (Sep) |
| `feature/computer_vision` | Gazebo sim + Nav2 + Eurobot 2026 arena + camera simulation | Includes `feature/nav2` |
| `feature/sim/simple_nav` | Gazebo sim of the simple navigator (GoToPose, waypoints) | Old (Jun 2026) |

## Packages (`src/`)

| Package | Responsibility |
| --- | --- |
| `myrobot_interfaces` | `NavigateToPose.action`, `MotorFeedback.msg` |
| `myrobot_description` | URDF/xacro model (CAD-generated base), meshes, RViz |
| `myrobot_hardware` | ros2_control `SystemInterface` plugin (C++), serial to motor controller. Firmware in [`firmware/`](src/myrobot_hardware/firmware/README.md) |
| `myrobot_localization` | MPU6050 driver, Madgwick filter, `robot_localization` EKF |
| `myrobot_control` | `simple_navigator` (`/navigate_to_pose` action server), `waypoint_follower` (client), `twist_relay` |
| `myrobot_utils` | Calibration and tuning tools, see [README](src/myrobot_utils/README.md) |
| `myrobot_bringup` | `real_robot.launch.py`, controller config, maps, waypoint tracks |

Other folders:
- [`cad/robot_base/`](cad/robot_base/README.md): parametric FreeCAD model of the base. It generates the URDF meshes.
- [`src/myrobot_hardware/firmware/`](src/myrobot_hardware/firmware/README.md): Arduino (`robot_control/`) and STM32F407 (`stm32f407_robot_control/`) firmware. PI and feedforward per wheel.

## Getting started

```bash
git clone -b feature/real/simple_nav https://github.com/AbdelbakiJeddi/ARE_Eurobot.git
cd ARE_Eurobot
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

Flash the motor controller first (see [firmware README](src/myrobot_hardware/firmware/README.md)). The default serial port is `/dev/ttyUSB0`, set in `myrobot_description/urdf/robot/robot_ros2_control.xacro`.

## Run

Full stack: hardware, localization, navigator and waypoint mission:
```bash
ros2 launch myrobot_bringup real_robot.launch.py
```

| Argument | Default | Effect |
| --- | --- | --- |
| `launch_navigation` | `true` | Start `simple_navigator` once controllers are active |
| `launch_follower` | `true` | Start `waypoint_follower` once the navigator is up |
| `use_sim_time` | `false` | Use the simulation clock |

Hardware only (no navigation):
```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=false
```

Navigation only (hardware already running):
```bash
ros2 launch myrobot_control control.launch.py
```

Waypoint tracks are in `myrobot_bringup/waypoints/` (`0_track.csv`, `8_track.csv`, `S_track.csv`, ...).

## Tuning

Order: motor PID and feedforward, then kinematics, then navigation PID. Steps are in the [`myrobot_utils` README](src/myrobot_utils/README.md).
For any gain change (PID, EKF, feedforward), record the old value, the new value and the reason in the commit message.

## Known issues / next steps
- Calibrate left/right feedforward independently on the real robot.
- EKF heading = wheel odometry + gyro only. A magnetometer or external pose would give absolute heading.
- Full hardware-in-the-loop navigation test pending.
