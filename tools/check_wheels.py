#!/usr/bin/env python3
import argparse
import math
import pathlib
import sys
import time

import serial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src" / "myrobot_hardware"))

from myrobot_hardware.kinematics import (
    DEFAULT_TICKS_PER_REV,
    DEFAULT_WHEEL_RADIUS,
    TWO_PI,
    format_wheel_command,
    parse_feedback_line,
)

WHEELS = ("left", "right")
MAX_SPEED = 20.0
SILENCE_LIMIT = 1.0
STALL_TIME = 0.5
RUNAWAY_SPEED = 1.0
SAME_WHEEL_TOLERANCE = 0.01


class WheelFault(Exception):
    pass


class Board:
    def __init__(self, port, baud):
        self.serial = serial.Serial(port, baud, timeout=0.1, write_timeout=0.5)

    def send(self, left, right):
        self.serial.write(format_wheel_command(left, right).encode("ascii"))

    def read(self):
        deadline = time.monotonic() + SILENCE_LIMIT
        while time.monotonic() < deadline:
            line = self.serial.readline().decode("ascii", errors="ignore")
            reading = parse_feedback_line(line)
            if reading is not None:
                return reading
        raise WheelFault("The board sends no data. Check power, the TX/RX wires and the port.")

    def read_fresh(self):
        self.serial.reset_input_buffer()
        return self.read()

    def close(self):
        try:
            self.send(0.0, 0.0)
            self.serial.flush()
        finally:
            self.serial.close()


def wheel_ticks(reading):
    return (reading.left_ticks, reading.right_ticks)


def wheel_speeds(reading):
    return (reading.left_vel, reading.right_vel)


def find_fault(targets, moved, moved_recently, speeds):
    for name, target, ticks, recent, speed in zip(WHEELS, targets, moved, moved_recently, speeds):
        if target and speed * math.copysign(1.0, target) < -RUNAWAY_SPEED:
            return (
                f"The {name} wheel counts the wrong way and runs away. If the wheel really turned "
                "the wrong way, swap its motor wires. If it turned the right way, its encoder is "
                "reversed: run the 'ticks' test."
            )
        if target and recent is not None and abs(recent) < 3:
            return (
                f"The {name} wheel counts nothing. If it turned, check its encoder. "
                "If it stood still, check its motor driver, enable wire and power."
            )
        if not target and abs(ticks) > 30:
            return f"The {name} wheel moved but was not asked to. Left and right are probably swapped."
    return None


def run(board, targets, seconds):
    first = board.read_fresh()
    start = time.monotonic()
    samples = []
    while time.monotonic() - start < seconds:
        board.send(*targets)
        reading = board.read()
        elapsed = time.monotonic() - start
        ticks = wheel_ticks(reading)
        moved = [now - before for now, before in zip(ticks, wheel_ticks(first))]
        older = [past for past_time, past, _ in samples if elapsed - past_time >= STALL_TIME]
        recent = [now - before for now, before in zip(ticks, older[-1])] if older else (None, None)
        fault = find_fault(targets, moved, recent, wheel_speeds(reading))
        if fault:
            raise WheelFault(fault)
        samples.append((elapsed, ticks, wheel_speeds(reading)))
    return samples


def stop(board, seconds=1.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        board.send(0.0, 0.0)
        board.read()


def steady_speed(samples, wheel, ticks_per_rev):
    steady = samples[len(samples) // 2:]
    duration = steady[-1][0] - steady[0][0]
    turned = steady[-1][1][wheel] - steady[0][1][wheel]
    return turned / duration / ticks_per_rev * TWO_PI


def speed_swing(samples, wheel, board_to_real):
    speeds = [speeds[wheel] * board_to_real for _, _, speeds in samples[len(samples) // 2:]]
    return max(speeds) - min(speeds)


def test_ticks(board, args):
    board.read_fresh()
    print("The motors stay off. Put a tape mark on each wheel and one on the frame next to it.")
    results = []
    for index, name in enumerate(WHEELS):
        input(f"\n{name.upper()} wheel: line up the marks, then press Enter.")
        before = wheel_ticks(board.read_fresh())
        input(f"Turn it {args.turns} full turns FORWARD, line up the marks, then press Enter.")
        after = wheel_ticks(board.read_fresh())
        moved = [now - then for now, then in zip(after, before)]
        other = 1 - index
        if abs(moved[other]) > abs(moved[index]):
            raise WheelFault(f"The {WHEELS[other]} encoder counted instead. The encoders are swapped.")
        if abs(moved[index]) < args.turns * 10:
            raise WheelFault(f"The {name} encoder counted only {moved[index]} ticks. Check its wires.")
        if moved[index] < 0:
            print(f"WRONG DIRECTION: flip {name.upper()}_ENC_SIGN in config.h, or swap encoder A and B.")
        results.append(abs(moved[index]) / args.turns)
        print(f"{name}: {moved[index]} ticks = {results[-1]:.1f} per turn")
    average = sum(results) / 2.0
    difference = abs(results[0] - results[1]) / average
    if difference > SAME_WHEEL_TOLERANCE:
        raise WheelFault(f"The wheels differ by {difference:.1%}. Count the turns again.")
    print(f"\nTicks per turn: {average:.1f} (the code uses {DEFAULT_TICKS_PER_REV:.0f})")


def test_speed(board, args):
    board.read_fresh()
    input("The wheels WILL turn. Lift the robot, keep a hand on the emergency stop, press Enter.")
    print("\nOne wheel at a time")
    for index, name in enumerate(WHEELS):
        for direction, label in ((1.0, "forward"), (-1.0, "backward")):
            targets = [0.0, 0.0]
            targets[index] = direction * 2.0
            run(board, targets, 1.5)
            stop(board)
            print(f"  {name} {label}: ok")

    board_to_real = args.firmware_ticks / args.ticks
    print(f"\nBoth wheels, {args.ticks:.0f} ticks per turn, speeds in rad/s")
    print(f"{'asked':>7} {'left':>7} {'right':>7} {'left swing':>11} {'right swing':>12} {'m/s':>7}")
    for speed in args.speeds:
        for target in (speed, -speed):
            samples = run(board, (target, target), args.seconds)
            left, right = (steady_speed(samples, wheel, args.ticks) for wheel in (0, 1))
            swings = [speed_swing(samples, wheel, board_to_real) for wheel in (0, 1)]
            ground = (left + right) / 2.0 * DEFAULT_WHEEL_RADIUS
            print(
                f"{target:7.2f} {left:7.2f} {right:7.2f} "
                f"{swings[0]:11.2f} {swings[1]:12.2f} {ground:7.3f}"
            )
            stop(board)


def parse_args():
    parser = argparse.ArgumentParser(description="Tests the wheels over serial, without ROS.")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    tests = parser.add_subparsers(dest="test", required=True)
    ticks = tests.add_parser("ticks", help="ticks per turn, wheels turned by hand")
    ticks.add_argument("--turns", type=int, default=10)
    speed = tests.add_parser("speed", help="direction and speed of both wheels, motors on")
    speed.add_argument("--ticks", type=float, default=DEFAULT_TICKS_PER_REV, help="measured ticks per turn")
    speed.add_argument(
        "--firmware-ticks", type=float, default=DEFAULT_TICKS_PER_REV, help="TICKS_PER_REV in the firmware"
    )
    speed.add_argument("--speeds", type=float, nargs="+", default=[1.5, 3.0, 6.0, 12.0])
    speed.add_argument("--seconds", type=float, default=3.0)
    args = parser.parse_args()
    if args.test == "ticks" and args.turns < 1:
        parser.error("--turns must be at least 1")
    if args.test == "speed":
        if min(args.ticks, args.firmware_ticks) <= 0:
            parser.error("ticks per turn must be above 0")
        if args.seconds < 1.0:
            parser.error("--seconds must be at least 1")
        if not all(0.0 < speed <= MAX_SPEED for speed in args.speeds):
            parser.error(f"--speeds must be above 0 and at most {MAX_SPEED:.0f} rad/s")
    return args


def main():
    args = parse_args()
    try:
        board = Board(args.port, args.baud)
    except serial.SerialException as exc:
        sys.exit(f"Cannot open {args.port}: {exc}")
    try:
        {"ticks": test_ticks, "speed": test_speed}[args.test](board, args)
    except WheelFault as fault:
        sys.exit(f"\nSTOPPED: {fault}")
    except serial.SerialException as exc:
        sys.exit(f"\nSTOPPED: serial connection lost: {exc}")
    except KeyboardInterrupt:
        sys.exit("\nStopped by you.")
    finally:
        try:
            board.close()
        except serial.SerialException:
            print("Could not send the stop command. The board stops the motors by itself after 0.5 s.")


if __name__ == "__main__":
    main()
