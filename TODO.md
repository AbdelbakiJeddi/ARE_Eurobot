# TODO — ARE_Eurobot (Eurobot 2027)

## 1. Core Stack Restructuring (Done)
- [x] Drop `ros2_control`, `diff_drive_controller`, `robot_localization` EKF, and `myrobot_utils`.
- [x] `base_node` (`myrobot_hardware`): direct serial `/cmd_vel` ↔ `/wheel/odom` + `/joint_states`.
- [x] `imu_node` (`myrobot_localization`): calibrated MPU6050 I2C driver → `/imu/data_raw`.
- [x] `localization_node` (`myrobot_localization`): custom 2D EKF (`/wheel/odom` + gyro Z + `/pose_anchor` hook + `/localization/reset_pose`).
- [x] `navigator_node` (`myrobot_control`): pure-Python `profile.py`, `fsm.py` (ALIGN, DRIVE, BRAKE, SETTLE, CREEP, ORIENT), `sim.py` offline simulator + thin ROS action server.
- [x] `mission_runner_node` (`myrobot_control`): YAML named-waypoint missions + `/mission/start`, `/mission/abort`, `/mission/status`.
- [x] Single bringup entrypoint (`real_robot.launch.py`) and single config (`config/robot.yaml`).

## 2. On-Robot Calibration & Verification (Next)
Every step is listed in [HARDWARE_TASKS.md](HARDWARE_TASKS.md), with room to log results. Nothing has been run on the robot yet.

## 3. Absolute Localization (ArUco Anchors)
- [x] Add USB (UVC) camera launch (`myrobot_vision` via `v4l2_camera`), `camera.xacro` frames, `/camera/image_raw` + `/camera/camera_info`.
- [x] Add checkerboard intrinsic calibration tool (`tools/calibrate_camera.py`) writing camera_info_manager YAML.
- [ ] Run intrinsic calibration on the real camera and install `camera_calibration.yaml` (see [HARDWARE_TASKS.md](HARDWARE_TASKS.md) §5).
- [ ] Measure camera mount pose and replace the placeholder extrinsics in `src/myrobot_description/urdf/robot/camera.xacro`.
- [ ] Add `aruco_anchor_node` publishing `PoseWithCovarianceStamped` to `/pose_anchor` (already wired into `localization_node` with Mahalanobis gating).

## 4. Eurobot 2027 Game Tasks
- [ ] **Task 1 & 2 (Stones — Walls, Towers, Gate):** finalize gripper/lift/storage CAD (stones are 320×110×110 mm; actuators stay < 350 mm) and add `actuator_node`.
- [ ] **Task 3 (Raise the Grail):** pickup from Throne Room and placement on stones or flat robot roof (> 30 cm, unfixed).
- [ ] **Task 4 (Attack Phase, 85–100 s):** SIMA nodes (wait in stables until 85 s, rush moats / touch opponent SIMA) + optional cannonball launcher.
- [ ] **Task 5 (Return of the King & Match Clock):** `match_clock_node` (85 s attack trigger, 100 s full stop + release) and `strategy_node` driving `navigator_node` + `mission_runner_node`.
