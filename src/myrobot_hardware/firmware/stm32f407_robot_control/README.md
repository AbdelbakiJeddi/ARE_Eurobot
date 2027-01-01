# STM32F407VG robot control firmware

Port of `../robot_control/robot_control.ino` (Arduino) to STM32F407VG (STM32F4DISCOVERY).
Same logic and same serial protocol: the `myrobot_hardware` `base_node` works unchanged.
It drives the two wheels through **two BTS7960 boards**, one per motor. The Arduino firmware in `../robot_control/` still drives one L298N.

## What is ported (1:1)
- PI velocity loop: Arduino `PID_v1` ported to C (`pid_v1.c`), computed every 20 ms (the .ino computes every 100 ms).
- Feedforward `kS*sign(v) + kV*v` per wheel, zero output when target is 0.
- Encoders 900 ticks/rev, left inverted, velocity = Δticks/dt.
- 50 Hz control, 50 Hz feedback, 500 ms command watchdog.
- PWM 0..255 scale, 490 Hz (`BOARD_PWM_FREQ_HZ`).

Gains: `Core/Inc/gains.h`. **They were measured with the L298N.** The BTS7960 loses less voltage, so the same PWM turns the wheel faster: measure kS and kV again before trusting them.

## How a wheel is driven
| Wanted | Enable | Forward PWM (RPWM) | Backward PWM (LPWM) |
|---|---|---|---|
| Forward | on | 0..255 | 0 |
| Backward | on | 0 | 0..255 |
| Stop, watchdog, fault | off | 0 | 0 |

With the enable off the wheel rolls freely, as it did with the L298N. With the enable on and both PWM at 0 it would brake; the firmware does not use that.

## Safety fixes on top of the .ino
| Change | Why | Switch |
|---|---|---|
| PI integrator held at 0 while a wheel's target is 0; restart computes at once | stale integral made the robot lurch/curve on the next move | `PID_RESET_ON_STOP` (0 = .ino) |
| PID limits shrink so PID + feedforward ≤ 255 | integral wound up behind a saturated output | — |
| Strict `L:<num>,R:<num>` parser, no `atof` | NaN/inf bricked the PID, truncated lines commanded 0 and fed the watchdog, `atof` pulled in `malloc` | — |
| Over-long line dropped whole; targets clamped to ±20 rad/s (same as `max_wheel_vel` in `robot.yaml`) | merged/garbled lines | `MAX_TARGET_VEL` |
| Fault handlers drive the enable and PWM pins low; IWDG resets after 100 ms stall | PWM is hardware: a CPU lock-up kept the motors driving | `BOARD_IWDG_TIMEOUT_MS` |
| Serial TX never blocks, drops a line if the buffer is full | control loop must not stall | — |

`PID_SAMPLE_TIME_MS` is 20, so the speed is corrected 50 times per second. With 100 (the .ino default) a fast motor swings around the wanted speed. If a wheel buzzes, lower `VELOCITY_FILTER_ALPHA` to 0.3 first.

## Two builds, one code
| | Match | Tuning |
|---|---|---|
| File to flash | `build/robot_match.bin` | `build/robot_tuning.bin` |
| Green LED | blinks slowly (1 per second) | blinks fast (5 per second) |
| Wheel control | `robot.c`, `gains.h` | the same |
| Change gains while running | no | yes |
| Detailed log | no | yes |

The tuning build only adds `tuning.c`. New gains are lost when the board restarts: write the good ones in `gains.h`, then build and flash the match version. **Before a match, check that the green LED blinks slowly.**

## Protocol, both builds
| Direction | Line |
|---|---|
| Pi → MCU | `L:<rad/s>,R:<rad/s>\n` |
| MCU → Pi (20 ms) | `L:<ticks>,<rad/s>,R:<ticks>,<rad/s>\n` |

## Extra lines of the tuning build
| Direction | Line |
|---|---|
| Pi → MCU, left wheel | `LP:<kP>,LI:<kI>,LD:<kD>,LKS:<kS>,LKV:<kV>\n` |
| Pi → MCU, right wheel | `RP:<kP>,RI:<kI>,RD:<kD>,RKS:<kS>,RKV:<kV>\n` |
| MCU → Pi (20 ms) | `T:<ms>,<wanted>,<real>,<power>,<kS/kV part>,<wanted>,<real>,<power>,<kS/kV part>\n`, first left, then right |
| MCU → Pi (1 s, and after each change) | `G:<left kP,kI,kD,kS,kV>,<right kP,kI,kD,kS,kV>\n` |

- Wanted and real are in rad/s, power is -255 to 255.
- All five values must be there. Limits: kP 100, kI 200, kD 5, kS 100, kV 30. A wrong line changes nothing, and the `G:` line shows the values really in use.
- These lines do not count as a speed command, so the 0.5 s stop still works.
- To measure kS and kV, set kP, kI and kD to 0 while the wheels stand still: then the power comes only from kS and kV.
- `base_node` ignores the lines `T:` and `G:`.

## Wiring
| Signal | STM32 pin |
|---|---|
| Right BTS7960: R_EN and L_EN, joined | PE7 |
| Right BTS7960: RPWM / LPWM | PE9 / PE11 (TIM1_CH1 / CH2) |
| Left BTS7960: R_EN and L_EN, joined | PE10 |
| Left BTS7960: RPWM / LPWM | PE13 / PE14 (TIM1_CH3 / CH4) |
| Left encoder A / B | PA15 / PB3 (TIM2) |
| Right encoder A / B | PB4 / PB5 (TIM3) |
| Serial TX / RX | PA2 / PA3 (USART2, 115200) |
| GND | GND of both BTS7960, the encoders and the serial adapter |

- Serial: PA2 → RX, PA3 → TX of a 3.3 V USB-TTL adapter (CP2102/CH340). Shows up as `/dev/ttyUSB0`, the port the plugin already uses.
- **Add a 10 kΩ pull-down on the enable line of each BTS7960** (PE7 and PE10). During reset/boot (and after a watchdog reset) the STM32 pins float.
- BTS7960 power: B+ / B- to the 12 V battery through the emergency stop, M+ / M- to the motor. R_IS and L_IS stay unconnected.
- BTS7960 VCC (logic): the STM32 gives 3.3 V signals, and the input chip on these modules differs between sellers. Check that the wheels turn reliably both ways before mounting the boards.
- Encoder pins are 5 V tolerant, but powering the encoders at 3.3 V is safer.
- LEDs: green blink = running, orange = command received, red = watchdog (no command for 500 ms).

## Build
```bash
cmake -S . -B build && cmake --build build -j
```
Output: `build/robot_match.{elf,bin,hex}` and `build/robot_tuning.{elf,bin,hex}`. Needs `arm-none-eabi-gcc`, `cmake`.
HAL/CMSIS from STM32CubeF4 v1.28.3 are in `vendor/` (BSD-3 / Apache-2.0).

## Flash (on-board ST-LINK)
```bash
STM32_Programmer_CLI -c port=SWD -w build/robot_match.bin 0x08000000 -rst
```
For tuning, flash `build/robot_tuning.bin`.
`STM32_Programmer_CLI` ships with STM32CubeIDE (`/opt/st/stm32cubeide_*/plugins/*cubeprogrammer*/tools/bin/`).

## Tests (host, no board)
```bash
tests/run_tests.sh
```
Checks protocol format vs plugin `sscanf`, PI+FF math, PID computed every 20 ms, watchdog, 50 Hz timing, parser rejection (NaN/inf/truncated/merged), integrator reset, anti-windup. For the tuning build: new values, refused values, log lines, and the same motor power as the match build.

## First power-up checks
1. Wheels off the ground.
2. Spin each wheel forward by hand: ticks must increase. If not, flip `LEFT_ENC_SIGN` / `RIGHT_ENC_SIGN` in `config.h` or swap A/B.
3. Send `L:2,R:2` lines: both wheels turn forward. If one turns backward, swap its motor wires. `python3 tools/check_wheels.py speed`, run from the root of the repo, does this step for you and stops a wheel that runs away.
