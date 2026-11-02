#!/usr/bin/env python3
"""
Interactive Arduino Motor PID & FeedForward Tuner.

Allows interactive step-response testing and gain tuning over serial:
  - Step response: commands target rad/s for N seconds, graphs response in terminal.
  - Symmetrical comparison: checks left vs right wheel tracking.
  - Live gain adjustment: Kp, Ki, Kd, kS (static friction), kV (velocity feedforward).
  - Generates the exact C++ constants for robot_control.ino.
"""

import math
import sys
import time
import serial


class ArduinoPIDTuner:
    def __init__(self, port="/dev/ttyUSB0", baud=115200):
        self.port = port
        self.baud = baud
        self.ser = None

        # Gains
        self.left_kp = 20.0
        self.left_ki = 5.0
        self.left_kd = 0.0
        self.left_ks = 30.0
        self.left_kv = 7.0

        self.right_kp = 20.0
        self.right_ki = 5.0
        self.right_kd = 0.0
        self.right_ks = 30.0
        self.right_kv = 7.0

    def connect(self):
        print(f"Connecting to Arduino on {self.port} @ {self.baud} baud...")
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
            time.sleep(2.0)  # wait for Arduino bootloader reset
            print("Connected! Initializing gains on Arduino...")
            self.send_gains()
            return True
        except Exception as e:
            print(f"Failed to connect to {self.port}: {e}")
            return False

    def send_line(self, line: str):
        if self.ser and self.ser.is_open:
            if not line.endswith("\n"):
                line += "\n"
            self.ser.write(line.encode())
            self.ser.flush()

    def send_gains(self):
        l_msg = f"LP:{self.left_kp},LI:{self.left_ki},LD:{self.left_kd},LKS:{self.left_ks},LKV:{self.left_kv}"
        r_msg = f"RP:{self.right_kp},RI:{self.right_ki},RD:{self.right_kd},RKS:{self.right_ks},RKV:{self.right_kv}"
        self.send_line(l_msg)
        time.sleep(0.05)
        self.send_line(r_msg)
        time.sleep(0.05)
        print("✓ Sent PID & FeedForward gains to Arduino.")

    def stop_motors(self):
        self.send_line("L:0.0,R:0.0")

    def read_feedback_sample(self):
        """Reads one parsed feedback line: (left_vel, right_vel, left_pwm, right_pwm)"""
        if not self.ser or not self.ser.is_open:
            return None
        line = self.ser.readline().decode('utf-8', errors='ignore').strip()
        if line.startswith("L:") and ",R:" in line:
            try:
                l_part, r_part = line.split(",R:", 1)
                l_vals = l_part.replace("L:", "").split(",")
                r_vals = r_part.split(",")
                return float(l_vals[1]), float(r_vals[1]), float(l_vals[2]), float(r_vals[2])
            except Exception:
                pass
        return None

    def run_step_test(self, target_vel=5.0, duration=2.5):
        """Commands a step velocity, collects samples, and prints tracking stats."""
        print(f"\n[Starting Step Response Test: Target = {target_vel:.1f} rad/s for {duration:.1f}s]")
        print("Ensure wheels can spin freely! Testing in 1 second...")
        time.sleep(1.0)

        # Flush buffer
        self.ser.reset_input_buffer()
        self.send_line(f"L:{target_vel},R:{target_vel}")

        t_start = time.time()
        samples = []  # (t, l_vel, r_vel, l_pwm, r_pwm)

        while (time.time() - t_start) < duration:
            sample = self.read_feedback_sample()
            if sample:
                t_rel = time.time() - t_start
                samples.append((t_rel, sample[0], sample[1], sample[2], sample[3]))
            time.sleep(0.01)

        self.stop_motors()
        print("Motors stopped. Analyzing tracking response...\n")

        if not samples:
            print("No feedback samples received. Check baud rate and serial stream.")
            return

        # Metrics
        l_vels = [s[1] for s in samples]
        r_vels = [s[2] for s in samples]

        # Steady state (last 40% of duration)
        steady_cutoff = int(len(samples) * 0.6)
        l_steady = sum(l_vels[steady_cutoff:]) / max(1, len(l_vels) - steady_cutoff)
        r_steady = sum(r_vels[steady_cutoff:]) / max(1, len(r_vels) - steady_cutoff)

        l_peak = max(l_vels)
        r_peak = max(r_vels)
        l_overshoot = max(0.0, ((l_peak - target_vel) / target_vel) * 100)
        r_overshoot = max(0.0, ((r_peak - target_vel) / target_vel) * 100)

        print("=" * 60)
        print("           STEP RESPONSE TRACKING METRICS")
        print("=" * 60)
        print(f"Target Velocity:       {target_vel:.2f} rad/s")
        print(f"Left Wheel Steady:     {l_steady:.2f} rad/s (Error: {l_steady - target_vel:+.2f} rad/s)")
        print(f"Right Wheel Steady:    {r_steady:.2f} rad/s (Error: {r_steady - target_vel:+.2f} rad/s)")
        print(f"Wheel Diff (L - R):    {l_steady - r_steady:+.2f} rad/s (Symmetry check)")
        print(f"Left Peak / Overshoot: {l_peak:.2f} rad/s ({l_overshoot:.1f}%)")
        print(f"Right Peak / Overshoot:{r_peak:.2f} rad/s ({r_overshoot:.1f}%)")
        print("=" * 60)

        # ASCII Graph of Step Response
        print("\nASCII Response Plot (L = Left, R = Right, * = Overlap, - = Target):")
        step_samples = samples[::max(1, len(samples) // 25)]
        max_v = max(target_vel * 1.3, max(l_peak, r_peak, 1.0))
        width = 40

        for s in step_samples:
            t = s[0]
            l_pos = min(width - 1, int((s[1] / max_v) * width))
            r_pos = min(width - 1, int((s[2] / max_v) * width))
            tgt_pos = min(width - 1, int((target_vel / max_v) * width))

            line = [" "] * width
            line[tgt_pos] = "|"
            if l_pos == r_pos:
                line[l_pos] = "*"
            else:
                line[l_pos] = "L"
                line[r_pos] = "R"
            print(f"{t:4.2f}s |{''.join(line)}| L:{s[1]:4.1f} R:{s[2]:4.1f}")
        print("=" * 60 + "\n")

    def print_code_snippet(self):
        print("\n" + "=" * 60)
        print("   ARDUINO FIRMWARE (robot_control.ino) CONFIG SNIPPET")
        print("=" * 60)
        print(f"// Left Wheel Gains")
        print(f"const double Kp_l = {self.left_kp:.2f};")
        print(f"const double Ki_l = {self.left_ki:.2f};")
        print(f"const double Kd_l = {self.left_kd:.2f};")
        print(f"const double kS_l = {self.left_ks:.2f};")
        print(f"const double kV_l = {self.left_kv:.2f};")
        print(f"\n// Right Wheel Gains")
        print(f"const double Kp_r = {self.right_kp:.2f};")
        print(f"const double Ki_r = {self.right_ki:.2f};")
        print(f"const double Kd_r = {self.right_kd:.2f};")
        print(f"const double kS_r = {self.right_ks:.2f};")
        print(f"const double kV_r = {self.right_kv:.2f};")
        print("=" * 60 + "\n")


def main():
    port = "/dev/ttyUSB0"
    if len(sys.argv) > 1:
        port = sys.argv[1]

    tuner = ArduinoPIDTuner(port=port)
    if not tuner.connect():
        print(f"Could not open {port}. Specify port e.g.: ./tune_arduino_pid.py /dev/ttyUSB1")
        return

    try:
        while True:
            print("\n=======================================================")
            print("   Arduino Motor PID & FeedForward Tuning Console      ")
            print("=======================================================")
            print(" [1] Run Step Response Test (Step velocity + plot)     ")
            print(" [2] Adjust Left Wheel Gains (Kp, Ki, Kd, kS, kV)      ")
            print(" [3] Adjust Right Wheel Gains (Kp, Ki, Kd, kS, kV)     ")
            print(" [4] Copy Left Gains to Right (Synchronize)            ")
            print(" [5] Export Arduino C++ Code Snippet                   ")
            print(" [q] Quit                                              ")
            print("=======================================================")
            choice = input("Select an option: ").strip().lower()

            if choice == '1':
                try:
                    vel = float(input("Enter target velocity rad/s [default 5.0]: ") or "5.0")
                    dur = float(input("Enter test duration seconds [default 2.5]: ") or "2.5")
                except ValueError:
                    vel, dur = 5.0, 2.5
                tuner.run_step_test(target_vel=vel, duration=dur)

            elif choice == '2':
                print(f"\nCurrent Left: Kp={tuner.left_kp}, Ki={tuner.left_ki}, Kd={tuner.left_kd}, kS={tuner.left_ks}, kV={tuner.left_kv}")
                for param in ["left_kp", "left_ki", "left_kd", "left_ks", "left_kv"]:
                    val = input(f"New {param} (press Enter to keep): ").strip()
                    if val:
                        setattr(tuner, param, float(val))
                tuner.send_gains()

            elif choice == '3':
                print(f"\nCurrent Right: Kp={tuner.right_kp}, Ki={tuner.right_ki}, Kd={tuner.right_kd}, kS={tuner.right_ks}, kV={tuner.right_kv}")
                for param in ["right_kp", "right_ki", "right_kd", "right_ks", "right_kv"]:
                    val = input(f"New {param} (press Enter to keep): ").strip()
                    if val:
                        setattr(tuner, param, float(val))
                tuner.send_gains()

            elif choice == '4':
                tuner.right_kp = tuner.left_kp
                tuner.right_ki = tuner.left_ki
                tuner.right_kd = tuner.left_kd
                tuner.right_ks = tuner.left_ks
                tuner.right_kv = tuner.left_kv
                tuner.send_gains()
                print("✓ Copied Left wheel gains to Right wheel.")

            elif choice == '5':
                tuner.print_code_snippet()

            elif choice == 'q':
                break
    except KeyboardInterrupt:
        pass
    finally:
        tuner.stop_motors()
        if tuner.ser:
            tuner.ser.close()
        print("Exited cleanly.")


if __name__ == '__main__':
    main()
