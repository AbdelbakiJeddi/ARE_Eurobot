# HARDWARE_TASKS.md — Real-Robot Checklist

> The single file tracking what must be done on physical hardware. Updated whenever code
> changes affect hardware steps. Work top to bottom; check off and log results at the bottom.

**Last updated:** 2026-12-23 (navigator logic redesigned: stop-and-verify, brake before re-align, creep. Nothing below has been run on hardware yet)

---

## 0. Safety / first power-up

- [ ] STM32 only: add 10 kΩ pull-downs on L298N ENA/ENB (pins float at boot → motors can lurch). See `src/myrobot_hardware/firmware/stm32f407_robot_control/README.md`.
- [ ] Do all first tests with the wheels off the ground.
- [ ] Confirm the motor controller shows up as `/dev/ttyUSB0` (set in `config/robot.yaml` if different).

## 1. Build & flash

- [ ] On the Pi: `colcon build` + `source install/setup.bash` (new stack has never been built).
- [ ] Flash motor firmware: Arduino `robot_control.ino` or STM32F407 (same serial protocol) — see `src/myrobot_hardware/firmware/README.md`.
- [ ] Sanity check: `ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=false` → `base_node` logs "Connected to motor controller", `/wheel/odom` updates when wheels are spun by hand.

## 2. Motor PID / feedforward

- [ ] Wheels off ground: `python3 tools/tune_arduino_pid.py /dev/ttyUSB0`.
- [ ] Paste tuned gains into firmware (`config.h` for STM32, constants in `robot_control.ino`).

## 3. Kinematics calibration (fixes odometry scale)

- [ ] Straight test → `wheel_radius`, spin test → `wheel_separation`:
  ```bash
  ros2 launch myrobot_bringup real_robot.launch.py launch_navigation:=false
  python3 tools/calibrate_kinematics.py
  ```
- [ ] Write results into `base_node:` section of `src/myrobot_bringup/config/robot.yaml`.
- Current values (from CAD, **unverified**): `wheel_radius: 0.0425`, `wheel_separation: 0.260`.

## 4. Localization check

- [ ] `imu_node` calibrates on boot (~2.5 s, keep robot still).
- [ ] Spin 90° / 180° / 360° (hand or `/cmd_vel`): `/odom` yaw must match the floor marks.
- [ ] If yaw drifts steadily: trim `gyro_bias` in `config/robot.yaml`.
- [ ] Drive 2 m straight: end pose within a few cm.

## 5. Navigator on the floor

- [ ] Single goals:
  ```bash
  ros2 action send_goal /navigate_to_pose myrobot_interfaces/action/NavigateToPose \
    "{target_pose: {x: 1.0, y: 0.0, theta: 0.0}}"
  ```
  or interactive: `python3 tools/tune_navigation.py`.
- [ ] 4-point lap: `ros2 launch myrobot_bringup real_robot.launch.py launch_mission:=true`.
- [ ] Tune with `tools/tune_navigation.py`, copy final values to `src/myrobot_control/config/navigator.yaml`, note old → new values here.
- [ ] Watch the end of each leg: the robot should ramp to a stop, wait, then turn. If it often creeps backwards at the end, raise `a_max` (it is stopping too gently) and re-test.
- [ ] If a turn stalls just short of its heading, raise `min_w_turn` (motor friction is winning).
- [ ] Measure motor lag: command 0.3 m/s from rest and time how long the wheels take to reach it. The simulator assumes 120 ms (`tools/sim_nav.py --lag`).

## 6. Match speed (Eurobot 2027 = 100 s)

- [ ] Once odometry is trustworthy: raise `v_max` / `a_max` (currently 0.3 m/s / 0.2 m/s² — too slow for match legs).

---

## Log

| Date | Task | Result |
| --- | --- | --- |
| 2026-12-23 | (rewrite done offline — nothing run on hardware yet) | — |
