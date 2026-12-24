# tools/ — Calibration & Tuning Scripts

Standalone scripts kept outside the ROS 2 runtime packages. Run them directly with `python3` after sourcing your ROS 2 workspace.

## Tuning Order

1. **Motor PID & FeedForward** — `tune_arduino_pid.py` (MCU firmware)
2. **Wheel Kinematics** — `calibrate_kinematics.py` (`wheel_radius`, `wheel_separation` in `config/robot.yaml`)
3. **Navigator PID & Profiler** — `tune_navigation.py` (`/navigator_node` parameters)
4. **Pose Check** — `odom_logger.py` (inspect `/odom` vs `/wheel/odom`)

## 1. Motor PID (`tune_arduino_pid.py`)

Requires the ROS stack stopped (`/dev/ttyUSB0` free), robot wheels off the ground, and `pid_tune.ino` flashed.

```bash
python3 tools/tune_arduino_pid.py /dev/ttyUSB0
```

Paste the tuned gains into `src/myrobot_hardware/firmware/robot_control/robot_control.ino` or `stm32f407_robot_control/Core/Inc/config.h`.

## 2. Kinematics Calibration (`calibrate_kinematics.py`)

Requires `base_node` running (without navigation):

```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=false
python3 tools/calibrate_kinematics.py
```

Update `wheel_radius` and `wheel_separation` in `src/myrobot_bringup/config/robot.yaml` with the measured values.

## 3. Navigator Parameters (`tune_navigation.py`)

Requires `base_node`, localization, and `navigator_node` running:

```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=true launch_mission:=false
python3 tools/tune_navigation.py
```

Updates parameters live on `/navigator_node`. Copy final values into `src/myrobot_control/config/navigator.yaml` (the only file the navigator reads).

## Offline Navigator Simulation (`sim_nav.py`)

Runs the real navigator on a simulated robot (motor lag, encoder quantisation) through six scenarios. No ROS needed:

```bash
python3 tools/sim_nav.py            # default: 120 ms motor lag
python3 tools/sim_nav.py --lag 0.25  # slower motors
python3 tools/sim_nav.py --v-max 0.8 --a-max 0.8
```

Prints time, result and final error per scenario. Use it after any change to `fsm.py` or `navigator.yaml`.

## 4. Odometry Logger (`odom_logger.py`)

```bash
python3 tools/odom_logger.py                          # fused /odom
python3 tools/odom_logger.py --topic /wheel/odom      # raw wheel odom
```
