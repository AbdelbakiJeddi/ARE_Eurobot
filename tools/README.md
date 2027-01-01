# tools/ — Calibration & Tuning Scripts

Standalone scripts kept outside the ROS 2 runtime packages. Run them directly with `python3` after sourcing your ROS 2 workspace.

## Tuning Order

0. **Wheel Check** — `check_wheels.py` (wiring, directions, `ticks_per_rev`, real speed)
1. **Motor PID & FeedForward** — `tune_arduino_pid.py` (MCU firmware)
2. **Wheel Kinematics** — `calibrate_kinematics.py` (`wheel_radius`, `wheel_separation` in `config/robot.yaml`)
3. **Navigator PID & Profiler** — `tune_navigation.py` (`/navigator_node` parameters)
4. **Pose Check** — `odom_logger.py` (inspect `/odom` vs `/wheel/odom`)
5. **Camera** — `calibrate_camera.py` (any camera in `src/myrobot_vision/config/cameras.yaml`), then `detect_tags.py`

## 0. Wheel Check (`check_wheels.py`)

Talks straight to the motor board (STM32 or Arduino). Stop the ROS stack first, so the serial port is free. Needs `python3-serial`.

**Ticks per turn.** The motors stay off; you turn each wheel by hand:

```bash
python3 tools/check_wheels.py ticks
```

Write the result in `src/myrobot_bringup/config/robot.yaml` (`ticks_per_rev`) **and** in the firmware (`TICKS_PER_REV`), then flash it.

**Directions and speed.** The wheels turn, so lift the robot and keep a hand on the emergency stop:

```bash
python3 tools/check_wheels.py speed --ticks 1320
```

Give your own measured number after `--ticks`. If the firmware no longer uses 900, add `--firmware-ticks` with its value. It first turns one wheel at a time, forward and backward, then both at 1.5, 3, 6 and 12 rad/s (`--speeds` to change).

| Column | Meaning |
|---|---|
| `asked` | speed sent to the board, rad/s |
| `left`, `right` | real average speed, from the ticks and `--ticks` |
| `left swing`, `right swing` | highest minus lowest speed once it is steady; one tick is already 0.35 at 900 ticks per turn |
| `m/s` | speed the robot would have on the ground with 66 mm wheels |

It stops the motors and names the likely cause when a wheel runs away, counts nothing, or moves when the other one was asked.

## 1. Motor PID (`tune_arduino_pid.py`)

Requires the ROS stack stopped (`/dev/ttyUSB0` free), robot wheels off the ground, and `pid_tune.ino` flashed. That firmware is for the Arduino with an L298N; the STM32 has its own tuning build.

```bash
python3 tools/tune_arduino_pid.py /dev/ttyUSB0
```

Paste the tuned gains into `src/myrobot_hardware/firmware/robot_control/robot_control.ino`. Do not copy them to the STM32: its motor drivers are different.

## 2. Kinematics Calibration (`calibrate_kinematics.py`)

Requires `base_node` running (without navigation):

```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=false
python3 tools/calibrate_kinematics.py
```

Check `ticks_per_rev` first with `check_wheels.py ticks` (section 0): it is now 900, but the old CAD notes say 1320 for a 1:30 gearbox. If you change it, tune the motors again (section 1).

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

## 6. Tags and Stones (`detect_tags.py`, `/vision/measure_wall`)

**See the tags.** Needs neither ROS nor a calibration:

```bash
python3 tools/detect_tags.py --save tags.png
```

It prints the tag numbers when they change, and `tags.png` is the newest picture with the tags drawn on it (red dot: the tag's own top left corner). `--images photo.jpg` looks at a photo instead. It knows the tags of the 2027 rules: 20 to 23 on the table (100 mm) and 13 on every stone (80 mm).

**Measure a stone wall.** `vision_node` starts with the camera (switch it off with `vision:=false`). It needs a calibrated camera and the robot model, so start the whole robot:

```bash
ros2 launch myrobot_bringup real_robot.launch.py launch_camera:=true
ros2 service call /vision/measure_wall myrobot_interfaces/srv/MeasureWall "{}"
ros2 run rqt_image_view rqt_image_view /vision/image     # the picture with tags and result
```

| `/vision/measure_wall` response | Meaning |
|---|---|
| `success`, `message` | `true` when the picture was measured (`stones: 0` means no stone seen); `false` with the reason when no fresh calibrated picture or TF is available |
| `stones` | lying stones seen on top of each other: 3 is a full wall, 0 is no stone seen |
| `standing` | one stone standing on its end |
| `x`, `y` | middle of the face towards the robot, in metres from the point between the wheels (x forward, y left) |
| `yaw` | turn needed to face it squarely, in radians, left is positive |

The node only runs detection when `/vision/measure_wall` is called or when something subscribes to `/vision/image`.

**Check it on the real robot.** Put a wall at a measured place, square to the robot, and compare. A wrong camera pose in `camera.xacro` gives a constant error; with the wall 335 mm from the wheels:

| Camera pose wrong by | Error |
|---|---|
| 1° up or down | 8 mm in `x` |
| 1° sideways | 4 mm in `y`, 1° in `yaw` |
| 1° rolled | 3 mm in `y`, 1.2° in `yaw` |
| 5 mm in height | 5 mm in `x` |

**Which camera.** The wide Pi camera should see all three tags of a wall from 0.30 m away or more. A USB camera with a normal lens (530 px focal length assumed at 640x480) is tilted too far down for the top one: it measures the place, but reports at most 2 stones. Both are calculated from the CAD pose, not tried.
