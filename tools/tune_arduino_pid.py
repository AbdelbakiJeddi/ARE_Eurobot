#!/usr/bin/env python3
"""Interactive serial motor PID & feedforward tuner."""

import sys
import time
import serial


class ArduinoPIDTuner:
    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 115200) -> None:
        self.port = port
        self.baud = baud
        self.ser = None

        self.left_kp = 15.0
        self.left_ki = 20.0
        self.left_kd = 0.0
        self.left_ks = 32.0
        self.left_kv = 7.0

        self.right_kp = 15.0
        self.right_ki = 20.0
        self.right_kd = 0.0
        self.right_ks = 32.0
        self.right_kv = 7.0

    def connect(self) -> bool:
        print(f"Connecting to motor controller on {self.port} @ {self.baud}...")
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
            time.sleep(2.0)
            self.send_gains()
            return True
        except Exception as exc:
            print(f"Failed to connect to {self.port}: {exc}")
            return False

    def send_line(self, line: str) -> None:
        if self.ser and self.ser.is_open:
            if not line.endswith("\n"):
                line += "\n"
            self.ser.write(line.encode("ascii"))
            self.ser.flush()

    def send_gains(self) -> None:
        self.send_line(
            f"LP:{self.left_kp},LI:{self.left_ki},LD:{self.left_kd},"
            f"LKS:{self.left_ks},LKV:{self.left_kv}"
        )
        time.sleep(0.05)
        self.send_line(
            f"RP:{self.right_kp},RI:{self.right_ki},RD:{self.right_kd},"
            f"RKS:{self.right_ks},RKV:{self.right_kv}"
        )
        time.sleep(0.05)
        print("Sent PID & FeedForward gains.")

    def stop_motors(self) -> None:
        self.send_line("L:0.0,R:0.0")

    def read_feedback_sample(self):
        if not self.ser or not self.ser.is_open:
            return None
        line = self.ser.readline().decode("utf-8", errors="ignore").strip()
        if line.startswith("L:") and ",R:" in line:
            try:
                l_part, r_part = line.split(",R:", 1)
                l_vals = l_part.replace("L:", "").split(",")
                r_vals = r_part.split(",")
                return float(l_vals[1]), float(r_vals[1])
            except Exception:
                pass
        return None

    def run_step_test(self, target_vel: float = 5.0, duration: float = 2.5) -> None:
        print(f"\n[Step Response: {target_vel:.1f} rad/s for {duration:.1f}s]")
        print("Ensure wheels are off the ground! Starting in 1s...")
        time.sleep(1.0)
        self.ser.reset_input_buffer()
        self.send_line(f"L:{target_vel},R:{target_vel}")

        t0 = time.monotonic()
        samples = []
        while (time.monotonic() - t0) < duration:
            sample = self.read_feedback_sample()
            if sample:
                samples.append((time.monotonic() - t0, sample[0], sample[1]))
            time.sleep(0.01)

        self.stop_motors()
        if not samples:
            print("No feedback received.")
            return

        cut = int(len(samples) * 0.6)
        l_steady = sum(s[1] for s in samples[cut:]) / max(1, len(samples) - cut)
        r_steady = sum(s[2] for s in samples[cut:]) / max(1, len(samples) - cut)
        print(f"Left steady:  {l_steady:.2f} rad/s (err {l_steady - target_vel:+.2f})")
        print(f"Right steady: {r_steady:.2f} rad/s (err {r_steady - target_vel:+.2f})")

    def print_code_snippet(self) -> None:
        print("\n# Paste into robot_control.ino or stm32f407_robot_control/Core/Inc/config.h:")
        print(f"KP_L={self.left_kp:.2f}, KI_L={self.left_ki:.2f}, KD_L={self.left_kd:.2f}, KS_L={self.left_ks:.2f}, KV_L={self.left_kv:.2f}")
        print(f"KP_R={self.right_kp:.2f}, KI_R={self.right_ki:.2f}, KD_R={self.right_kd:.2f}, KS_R={self.right_ks:.2f}, KV_R={self.right_kv:.2f}\n")


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    tuner = ArduinoPIDTuner(port=port)
    if not tuner.connect():
        return
    try:
        while True:
            print("\n[1] Step Test  [2] Edit Left  [3] Edit Right  [4] Copy L->R  [5] Export  [q] Quit")
            choice = input("Select: ").strip().lower()
            if choice == "1":
                v = input("Target rad/s [5.0]: ").strip()
                d = input("Duration s [2.5]: ").strip()
                tuner.run_step_test(float(v) if v else 5.0, float(d) if d else 2.5)
            elif choice == "2":
                for attr in ["left_kp", "left_ki", "left_kd", "left_ks", "left_kv"]:
                    val = input(f"{attr} [{getattr(tuner, attr)}]: ").strip()
                    if val:
                        setattr(tuner, attr, float(val))
                tuner.send_gains()
            elif choice == "3":
                for attr in ["right_kp", "right_ki", "right_kd", "right_ks", "right_kv"]:
                    val = input(f"{attr} [{getattr(tuner, attr)}]: ").strip()
                    if val:
                        setattr(tuner, attr, float(val))
                tuner.send_gains()
            elif choice == "4":
                tuner.right_kp, tuner.right_ki, tuner.right_kd = tuner.left_kp, tuner.left_ki, tuner.left_kd
                tuner.right_ks, tuner.right_kv = tuner.left_ks, tuner.left_kv
                tuner.send_gains()
            elif choice == "5":
                tuner.print_code_snippet()
            elif choice == "q":
                break
    except KeyboardInterrupt:
        pass
    finally:
        tuner.stop_motors()
        if tuner.ser:
            tuner.ser.close()


if __name__ == "__main__":
    main()
