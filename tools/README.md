# tools/ — Calibration & Tuning Scripts

Standalone scripts kept outside the ROS 2 runtime packages. Run them directly with `python3` after sourcing your ROS 2 workspace.

## Tuning Order

1. **Motor PID & FeedForward** — `tune_arduino_pid.py` (MCU firmware)
2. **Wheel Kinematics** — `calibrate_kinematics.py` (`wheel_radius`, `wheel_separation` in `config/robot.yaml`)
3. **Navigator PID & Profiler** — `tune_navigation.py` (`/navigator_node` parameters)
4. **Pose Check** — `odom_logger.py` (inspect `/odom` vs `/wheel/odom`)
5. **Camera Intrinsics** — `calibrate_camera.py` (`camera_calibration.yaml` in `src/myrobot_vision/config/`)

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

Check `ticks_per_rev` first (now 900; the old CAD notes say 1320 for a 1:30 gearbox). With `base_node` running, watch `ros2 topic echo /joint_states` and turn one wheel by hand exactly 10 turns: its position must change by 62.8 rad. If not, the right value is 900 × measured / 62.8. Change it in `src/myrobot_bringup/config/robot.yaml` **and** in the firmware (`TICKS_PER_REV`), then tune the motors again (section 1).

The script starts from the values in `src/myrobot_bringup/config/robot.yaml`; write the corrected `wheel_radius` and `wheel_separation` back there, rebuild (`colcon build --packages-select myrobot_bringup`) and restart `base_node` before the next run.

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

## 5. Camera Intrinsics (`calibrate_camera.py`)

Requires a USB (UVC) camera and OpenCV (`sudo apt install python3-opencv`; rosdep also pulls it via `myrobot_vision`).

Default board: **9x6 inner corners** (10x7 squares, 25 mm each). Print one, mount it flat, and measure the square size. For a different board pass `--cols`, `--rows`, `--square-size` (metres).

Headless on the Pi (works over SSH):

```bash
python3 tools/calibrate_camera.py --device /dev/video0 --auto --no-display
```

Show the whole board to the camera; it captures 20 views at 1 s intervals. Move and tilt the board between captures so it fills the frame at several distances, angles and corners (especially near the image edges). Ctrl+C aborts.

With a monitor, omit `--auto --no-display`: a preview opens, SPACE captures a detected board, `c` calibrates, `q`/ESC quits. Add `--save-images DIR` to keep the captured frames, and use `--images DIR` later to re-calibrate from a directory without the camera.

The script runs OpenCV `calibrateCamera` and writes camera_info_manager YAML (`K`, plumb_bob `D`, `R`, `P`, RMS) to `src/myrobot_vision/config/camera_calibration.yaml`. Re-run if RMS > 1 px with sharper frames and more views. Rebuild so the YAML is installed, then launch:

```bash
colcon build --packages-select myrobot_vision
ros2 launch myrobot_vision camera.launch.py video_device:=/dev/video0
```

Topics: `/camera/image_raw` (`rgb8`) and `/camera/camera_info`, both in `camera_optical_frame`. They also start with the full stack via `ros2 launch myrobot_bringup real_robot.launch.py launch_camera:=true`. If the camera rejects `YUYV` or `640x480`, check `v4l2-ctl --list-formats-ext` and edit `pixel_format` / `image_size` in `src/myrobot_vision/config/camera.yaml` (rebuild, and re-calibrate if the resolution changes).

Camera frames `camera_link` / `camera_optical_frame` are defined in `src/myrobot_description/urdf/robot/camera.xacro`. The pose comes from the CAD: lens 117 mm in front of the axle, 328.5 mm above the floor, 29° down. Measure it again on the real robot.
