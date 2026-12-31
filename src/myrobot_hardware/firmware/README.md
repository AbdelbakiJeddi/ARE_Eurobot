# Firmware — motor control & tuning

Two firmwares with the same serial protocol, so `base_node` (`src/myrobot_hardware`) works with either one.

## Files
- `robot_control/robot_control.ino` — firmware for the Arduino Uno with one L298N. Per-wheel PI velocity
  loop with feedforward, at 50 Hz: `pwm = PI_output + kS*sign(v) + kV*v`.
- `pid_tune/pid_tune.ino` — same loop, but the gains (`Kp`, `Ki`, `Kd`, `kS`, `kV` per wheel) can be
  changed over serial while it runs. Driven by `tools/tune_arduino_pid.py`.
- `stm32f407_robot_control/` — the firmware of the final robot: the same control on an STM32F407VG
  (CMake + HAL), with two BTS7960 drivers instead of one L298N and a few safety fixes. See its [README](stm32f407_robot_control/README.md).

## Serial protocol (115200 baud)
| Direction | Line |
|---|---|
| Host → MCU | `L:<rad/s>,R:<rad/s>\n` |
| MCU → host, every 20 ms | `L:<ticks>,<rad/s>,R:<ticks>,<rad/s>\n` |

No command for 500 ms and the MCU stops the motors.

## Tuning workflow (do this on real hardware)
1. **Raise the robot** so the wheels spin freely, and stop the ROS stack so the serial port is free.
2. Flash `pid_tune.ino`, then run `python3 tools/tune_arduino_pid.py /dev/ttyUSB0` from the repo root.
3. Run a step test, edit the gains until both wheels reach the target together without overshoot or
   steady error, then export them (menu entry 5).
4. Paste the gains into `robot_control.ino` or `stm32f407_robot_control/Core/Inc/config.h`, flash the
   main firmware and drive straight on the floor.
5. (Optional) Repeat on the floor (loaded) for the final gains.

## Why both wheels need their own gains
The motors/gears/wheels are not identical. A single shared `kS`/`kV` forces the PI loop to
absorb the difference, which it cannot do symmetrically → the robot curves. Calibrate each
wheel independently.
