# STM32F407VG robot control firmware

Port of `../robot_control/robot_control.ino` (Arduino) to STM32F407VG (STM32F4DISCOVERY).
Same logic, same gains, same serial protocol: the `myrobot_hardware` `base_node` works unchanged.
The Arduino firmware stays in `../robot_control/` and still works.

## What is ported (1:1)
- PI velocity loop: Arduino `PID_v1` ported to C (`pid_v1.c`), incl. its 100 ms SampleTime.
- Feedforward `kS*sign(v) + kV*v` per wheel, zero output when target is 0.
- Encoders 900 ticks/rev, left inverted, velocity = Δticks/dt.
- 50 Hz control, 50 Hz feedback, 500 ms command watchdog.
- PWM 0..255 scale, 490 Hz (same as Uno pins 9/10, where kS/kV were measured).

Gains: `Core/Inc/config.h`.

## Safety fixes on top of the .ino
| Change | Why | Switch |
|---|---|---|
| PI integrator held at 0 while a wheel's target is 0; restart computes at once | stale integral made the robot lurch/curve on the next move | `PID_RESET_ON_STOP` (0 = .ino) |
| PID limits shrink so PID + feedforward ≤ 255 | integral wound up behind a saturated output | — |
| Strict `L:<num>,R:<num>` parser, no `atof` | NaN/inf bricked the PID, truncated lines commanded 0 and fed the watchdog, `atof` pulled in `malloc` | — |
| Over-long line dropped whole; targets clamped to ±20 rad/s (same as `max_wheel_vel` in `robot.yaml`) | merged/garbled lines | `MAX_TARGET_VEL` |
| Fault handlers drive EN/IN pins low; IWDG resets after 100 ms stall | PWM is hardware: a CPU lock-up kept the motors driving | `BOARD_IWDG_TIMEOUT_MS` |
| Serial TX never blocks, drops a line if the buffer is full | control loop must not stall | — |

`PID_SAMPLE_TIME_MS` is now wired (still 100 ms, .ino default).

## Protocol (unchanged)
| Direction | Line |
|---|---|
| Pi → MCU | `L:<rad/s>,R:<rad/s>\n` |
| MCU → Pi (20 ms) | `L:<ticks>,<rad/s>,R:<ticks>,<rad/s>\n` |

## Wiring
| Signal | STM32 pin | Arduino pin |
|---|---|---|
| L298N enA (right PWM) | PE9 (TIM1_CH1) | D10 |
| L298N enB (left PWM) | PE11 (TIM1_CH2) | D9 |
| IN1 / IN2 (right dir) | PE7 / PE8 | D7 / D8 |
| IN3 / IN4 (left dir) | PE10 / PE12 | D6 / D5 |
| Left encoder A / B | PA15 / PB3 (TIM2) | D2 / A1 |
| Right encoder A / B | PB4 / PB5 (TIM3) | D3 / D4 |
| Serial TX / RX | PA2 / PA3 (USART2, 115200) | USB |
| GND | GND | GND |

- Serial: PA2 → RX, PA3 → TX of a 3.3 V USB-TTL adapter (CP2102/CH340). Shows up as `/dev/ttyUSB0`, the port the plugin already uses.
- **Add 10 kΩ pull-downs on L298N ENA/ENB.** During reset/boot (and after a watchdog reset) the STM32 pins float.
- Encoder pins are 5 V tolerant, but powering the encoders at 3.3 V is safer.
- LEDs: green blink = running, orange = command received, red = watchdog (no command for 500 ms).

## Build
```bash
cmake -S . -B build && cmake --build build -j
```
Output: `build/stm32f407_robot_control.{elf,bin,hex}`. Needs `arm-none-eabi-gcc`, `cmake`.
HAL/CMSIS from STM32CubeF4 v1.28.3 are in `vendor/` (BSD-3 / Apache-2.0).

## Flash (on-board ST-LINK)
```bash
STM32_Programmer_CLI -c port=SWD -w build/stm32f407_robot_control.bin 0x08000000 -rst
```
`STM32_Programmer_CLI` ships with STM32CubeIDE (`/opt/st/stm32cubeide_*/plugins/*cubeprogrammer*/tools/bin/`).

## Tests (host, no board)
```bash
tests/run_tests.sh
```
Checks protocol format vs plugin `sscanf`, PI+FF math, PID_v1 100 ms gating, watchdog, 50 Hz timing, parser rejection (NaN/inf/truncated/merged), integrator reset, anti-windup.

## First power-up checks
1. Wheels off the ground.
2. Spin each wheel forward by hand: ticks must increase. If not, flip `LEFT_ENC_SIGN` / `RIGHT_ENC_SIGN` in `config.h` or swap A/B.
3. Send `L:2,R:2` lines: both wheels turn forward. If one turns backward, swap its motor wires.
