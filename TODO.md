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
- [ ] Flash and verify STM32F407 (or Arduino) motor controller with `base_node`.
- [ ] Run `tools/calibrate_kinematics.py` (straight 1.5–2 m + 5× spin) and update `wheel_radius` / `wheel_separation` in `config/robot.yaml`.
- [ ] Verify gyro fusion: spin 90°/180°/360° and compare `/odom` vs floor marks.
- [ ] Run `test_square.yaml` 4-point mission on the floor (`launch_mission:=true`).
- [ ] Raise `v_max` / `a_max` once odometry is verified (100 s match needs faster cruise than 0.3 m/s).

## 3. Absolute Localization (ArUco Anchors)
- [ ] Add camera driver node (`v4l2_camera` / `usb_cam`) + checkerboard calibration.
- [ ] Add `aruco_anchor_node` publishing `PoseWithCovarianceStamped` to `/pose_anchor` (already wired into `localization_node` with Mahalanobis gating).

## 4. Eurobot 2027 Game Tasks
- [ ] **Task 1 & 2 (Stones — Walls, Towers, Gate):** finalize gripper/lift/storage CAD (stones are 320×110×110 mm; actuators stay < 350 mm) and add `actuator_node`.
- [ ] **Task 3 (Raise the Grail):** pickup from Throne Room and placement on stones or flat robot roof (> 30 cm, unfixed).
- [ ] **Task 4 (Attack Phase, 85–100 s):** SIMA nodes (wait in stables until 85 s, rush moats / touch opponent SIMA) + optional cannonball launcher.
- [ ] **Task 5 (Return of the King & Match Clock):** `match_clock_node` (85 s attack trigger, 100 s full stop + release) and `strategy_node` driving `navigator_node` + `mission_runner_node`.
