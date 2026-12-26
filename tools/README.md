# tools/ — Calibration & Tuning Scripts

Standalone scripts kept outside the ROS 2 runtime packages. Run them directly with `python3` after sourcing your ROS 2 workspace.

## Tuning Order

1. **Motor PID & FeedForward** — `tune_arduino_pid.py` (MCU firmware)
2. **Wheel Kinematics** — `calibrate_kinematics.py` (`wheel_radius`, `wheel_separation` in `config/robot.yaml`)
3. **Navigator PID & Profiler** — `tune_navigation.py` (`/navigator_node` parameters)
4. **Pose Check** — `odom_logger.py` (inspect `/odom` vs `/wheel/odom`)
5. **Camera** — `calibrate_camera.py` (any camera in `src/myrobot_vision/config/cameras.yaml`), then `detect_tags.py`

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

## 5. Camera Calibration (`calibrate_camera.py`)

Works for any camera. All cameras are listed in `src/myrobot_vision/config/cameras.yaml`; the line `active:` says which one the robot uses. Needs OpenCV (`sudo apt install python3-opencv`).

**Change to another camera:**
1. In `cameras.yaml`, copy a block, give it a new name and fill in driver, device, picture size and lens type. Set `active:` to that name.
2. Turn autofocus off under `controls:`. A change of focus makes the calibration wrong.
3. Calibrate it (below), then rebuild: `colcon build --packages-select myrobot_vision`.
4. If the lens sits at another place on the robot, correct the pose in `src/myrobot_description/urdf/robot/camera.xacro`.

Each camera and picture size keeps its own file, `src/myrobot_vision/config/calibration/<camera>_<width>x<height>.yaml`, so you can switch back without calibrating again.

**Calibrate.** Default board: **9x6 inner corners** (10x7 squares, 25 mm each). Print it, glue it on something flat, and measure the squares. For another board pass `--cols`, `--rows`, `--square-size` (metres).

USB camera, over SSH, with the camera node stopped:

```bash
python3 tools/calibrate_camera.py --auto --no-display
```

Any other camera, with its ROS driver running in another terminal:

```bash
ros2 launch myrobot_vision camera.launch.py camera:=pi_camera3_wide
python3 tools/calibrate_camera.py --camera pi_camera3_wide --auto --no-display
```

Hold the board still for each picture, then move it. It takes 20 views and says which parts of the picture are still missing. A view counts only if the board has moved. Bring the board to the edges and tilt it left, right, up and down.

With a monitor, leave out `--auto --no-display`: SPACE takes a view, `c` calibrates, `q` stops. `--save-images DIR` keeps the pictures, and `--images DIR` calibrates from them later, for example to try another lens type.

**A poor result is not saved** and the old file stays: error above 1 px, board never near the edges, or never tilted. The tool says what to do better. `--force` saves it anyway.

**Use it:**

```bash
ros2 launch myrobot_vision camera.launch.py                      # the active camera
ros2 launch myrobot_vision camera.launch.py camera:=usb_camera   # another one
ros2 launch myrobot_bringup real_robot.launch.py launch_camera:=true
```

Every camera publishes `/camera/image_raw` and `/camera/camera_info` in `camera_optical_frame`, so the other nodes do not change with the camera. The launch prints a warning when the camera has no calibration for its picture size.

**Raspberry Pi cameras** use the driver `camera_ros` (`sudo apt install ros-jazzy-camera-ros`). The Camera Module 3 also needs Raspberry Pi's own version of libcamera, which on Ubuntu must be built from source; see the [camera_ros instructions](https://github.com/christianrauch/camera_ros). Not tried on our robot yet.

The camera pose in `camera.xacro` comes from the CAD: lens 117 mm in front of the axle, 328.5 mm above the floor, 29° down. Measure it again on the real robot.

## 6. See the Tags (`detect_tags.py`)

Checks that the camera finds the ArUco tags. It needs neither ROS nor a calibration:

```bash
python3 tools/detect_tags.py --save tags.png
```

It prints the tag numbers when they change, and `tags.png` is the newest picture with the tags drawn on it (red dot: the tag's own top left corner). `--images photo.jpg` looks at a photo instead.

`src/myrobot_vision/config/tags.yaml` lists the tags of the 2027 rules: 20 to 23 on the table (100 mm) and 13 on every stone (80 mm). All other numbers are ignored.

With ROS, `camera.launch.py` also starts `tag_detector_node` (switch it off with `detect_tags:=false`):

```bash
ros2 topic echo /vision/tags          # numbers and corners, one message per picture
ros2 run rqt_image_view rqt_image_view /vision/tags_image
```

In drawn pictures with the camera at its CAD position, a table tag is found up to about 0.9 m away at 640x480 (USB camera, 530 px focal length assumed) and about 1.3 m with the Pi camera at 2304x1296. Expect a little less on the real table.
