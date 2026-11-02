# myrobot_utils — Calibration & Tuning

## Tuning Workflow Order

1. **Motor PID & FeedForward** (`tune_arduino_pid.py`)
2. **Kinematics** (`calibrate_kinematics.py`)
3. **Navigation PID & Profiler** (`tune_navigation.py`)
4. **Verification** (`odom_logger.py`, `wheel_odometry_logger.py`)

---

## 1. Motor PID & FeedForward (`tune_arduino_pid.py`)

Tunes wheel velocity PID ($K_p, K_i, K_d$) and FeedForward ($k_S, k_V$) over serial.

* **Prerequisites**:
  * ROS stack stopped (`/dev/ttyUSB0` free).
  * Robot wheels off the ground.
* **Run**:

  ```bash
  python3 src/myrobot_utils/myrobot_utils/tune_arduino_pid.py
  ```

* **Actions**:
  * Step response test (commands velocity step, prints rise time, overshoot, steady-state error).
  * Adjust left/right gains interactively.
* **Config Target**:
  Paste generated constants into `src/myrobot_hardware/firmware/pid_tune/pid_tune.ino` (or `robot_control.ino`):

  ```cpp
  #define LEFT_KP  ...
  #define LEFT_KI  ...
  #define LEFT_KS  ...
  #define LEFT_KV  ...
  ```

---

## 2. Kinematics Calibration (`calibrate_kinematics.py`)

Calibrates `wheel_radius` and `wheel_separation` against ground truth tape measurements.

* **Prerequisites**:
  * Hardware running without navigation:

    ```bash
    ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=false
    ```

  * Floor space with tape measure.
* **Run**:

  ```bash
  ros2 run myrobot_utils calibrate_kinematics.py
  ```

* **Tests**:
  * **Straight (1.5 m)**: Enter measured distance $\to$ computes `wheel_radius`.
  * **Spin (5× 360°)**: Enter orientation error $\to$ computes `wheel_separation`.
* **Config Target**:
  Update `src/myrobot_hardware/config/controllers.yaml`:

  ```yaml
  myrobot_controller:
    ros__parameters:
      wheel_separation: <value>
      wheel_radius: <value>
  ```

---

## 3. Navigation PID & Profiler (`tune_navigation.py`)

Tunes rotation PID (`kp, ki, kd`), trapezoid profiler (`v_max, a_max`), and tolerances on running `simple_navigator`.

* **Prerequisites**:
  * Stack running with navigation, follower disabled:

    ```bash
    ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=true launch_follower:=false
    ```

* **Run**:

  ```bash
  ros2 run myrobot_utils tune_navigation.py
  ```

* **Actions**:
  * `[1]` In-place rotation test ($\pm 90^\circ, 180^\circ$) $\to$ logs overshoot and settle time.
  * `[2]` Straight line test ($1.0\text{ m}, 2.0\text{ m}$) $\to$ logs acceleration, top speed, braking distance.
  * `[3]` Set parameters live via `/simple_navigator/set_parameters`.
  * `[4]` Save to YAML.
* **Config Target**:
  `src/myrobot_control/config/simple_navigator.yaml`

---

## 4. Parameter-Based Motor Tuner (`pid_gains_tunning.py`)

Alternative ROS 2 node for motor tuning via `ros2 param` / `rqt_reconfigure`.

* **Prerequisites**:
  * ROS stack stopped (`/dev/ttyUSB0` free).
* **Run**:

  ```bash
  ros2 run myrobot_utils pid_gains_tunning.py
  ```

* **Adjust**:

  ```bash
  ros2 param set /pid_tunning left_kp 25.0
  ros2 param set /pid_tunning left_velocity 5.0
  ```

* **Feedback Topic**:
  `/motor_feedback` (`myrobot_interfaces/msg/MotorFeedback`)

---

## 5. Diagnostic Tools

### Wheel Distance Logger (`wheel_odometry_logger.py`)

Computes distance rolled by each wheel from `/joint_states`.

```bash
ros2 run myrobot_utils wheel_odometry_logger.py
```

### Odometry Pose Logger (`odom_logger.py`)

Prints $(x, y, \text{yaw})$.

```bash
# EKF filtered odom
ros2 run myrobot_utils odom_logger.py

# Raw wheel controller odom
ros2 run myrobot_utils odom_logger.py --ros-args -p odom_topic:=/myrobot_controller/odom
```

### Waypoint Visualizer (`path_visualizer.py`)

Plots CSV waypoint tracks offline.

```bash
ros2 run myrobot_utils path_visualizer.py --ros-args -p waypoints_file:=0_track.csv
```
