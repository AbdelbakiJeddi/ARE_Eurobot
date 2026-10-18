#!/usr/bin/env python3
"""
MPU-9265 / MPU-9250 / MPU-6500 ROS 2 Driver Node with Enhanced Filtering.

Engineered for precision robot odometry & EKF dead-reckoning:
  - Supports MPU9265, MPU9250, MPU9255, and MPU6500 (WHO_AM_I detection).
  - Robust PLL clock selection & Hardware DLPF (41 Hz gyro / 44.8 Hz accel).
  - Configurable gyro range (default ±500°/s) and accel range (default ±2g).
  - High-precision startup calibration with outlier rejection and sample variance estimation.
  - Dynamically populates realistic covariances for robot_localization EKF.
  - Low-pass filter (Exponential Moving Average) to eliminate motor PWM ripple.
  - Near-zero deadband filter to eliminate phantom heading drift while stopped.
  - Stationary zero-velocity bias tracking (ZUPT) via /myrobot_controller/odom feedback.
  - Internal temperature monitoring and auto-reconnect on I2C bus error.
"""

import math
import struct
import time
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Temperature
from nav_msgs.msg import Odometry

try:
    import smbus2
except ImportError:
    import smbus as smbus2


# ── MPU-9265 / MPU-9250 / MPU-6500 Register Map ─────────────────────────────
REG_SMPLRT_DIV   = 0x19
REG_CONFIG       = 0x1A
REG_GYRO_CONFIG  = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_CONFIG2 = 0x1D
REG_INT_PIN_CFG  = 0x37
REG_INT_ENABLE   = 0x38
REG_ACCEL_XOUT_H = 0x3B      # 14-byte burst read start (Accel + Temp + Gyro)
REG_TEMP_OUT_H   = 0x41
REG_GYRO_XOUT_H  = 0x43
REG_PWR_MGMT_1   = 0x6B
REG_PWR_MGMT_2   = 0x6C
REG_WHO_AM_I     = 0x75

# WHO_AM_I signatures
CHIP_MPU9250 = 0x71
CHIP_MPU9255 = 0x73
CHIP_MPU6500 = 0x70
CHIP_MPU6050 = 0x68

GRAVITY = 9.80665


class MPU9265Driver(Node):

    def __init__(self):
        super().__init__("mpu9265_driver")

        # ── ROS Parameters ───────────────────────────────────────────────────
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", 0x68)
        self.declare_parameter("publish_rate", 100.0)      # Hz
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("calibration_samples", 800)
        self.declare_parameter("gyro_fs_sel", 1)           # 0: ±250, 1: ±500, 2: ±1000, 3: ±2000 °/s
        self.declare_parameter("accel_fs_sel", 0)          # 0: ±2g, 1: ±4g, 2: ±8g, 3: ±16g
        self.declare_parameter("filter_alpha", 0.70)       # EMA smoothing factor (0 < alpha <= 1)
        self.declare_parameter("enable_deadband", True)    # Suppress micro-noise when stopped
        self.declare_parameter("deadband_thresh", 0.0035)  # rad/s (approx 0.2 °/s)
        self.declare_parameter("stationary_zupt", True)    # Dynamic zero-velocity drift compensation
        self.declare_parameter("publish_temperature", False)

        self.i2c_bus_num_ = int(self.get_parameter("i2c_bus").value)
        self.i2c_addr_ = int(self.get_parameter("i2c_address").value)
        self.rate_hz_ = float(self.get_parameter("publish_rate").value)
        self.frame_id_ = str(self.get_parameter("frame_id").value)
        self.cal_samples_ = int(self.get_parameter("calibration_samples").value)
        self.gyro_fs_ = int(self.get_parameter("gyro_fs_sel").value)
        self.accel_fs_ = int(self.get_parameter("accel_fs_sel").value)
        self.filter_alpha_ = float(self.get_parameter("filter_alpha").value)
        self.enable_deadband_ = bool(self.get_parameter("enable_deadband").value)
        self.deadband_thresh_ = float(self.get_parameter("deadband_thresh").value)
        self.stationary_zupt_ = bool(self.get_parameter("stationary_zupt").value)
        self.pub_temp_ = bool(self.get_parameter("publish_temperature").value)

        # Scale Factors based on Full-Scale Selection
        # Gyro LSB/(deg/s)
        self.gyro_scale_map = {0: 131.0, 1: 65.5, 2: 32.8, 3: 16.4}
        # Accel LSB/g
        self.accel_scale_map = {0: 16384.0, 1: 8192.0, 2: 4096.0, 3: 2048.0}

        self.gyro_scale_ = self.gyro_scale_map.get(self.gyro_fs_, 65.5)
        self.accel_scale_ = self.accel_scale_map.get(self.accel_fs_, 16384.0)

        # ── Calibration Offsets & Variances ──────────────────────────────────
        self.acc_off_x = 0.0
        self.acc_off_y = 0.0
        self.acc_off_z = 0.0
        self.gyro_off_x = 0.0
        self.gyro_off_y = 0.0
        self.gyro_off_z = 0.0

        self.gyro_var_z = 1e-4  # Default variance (rad/s)^2
        self.accel_var = 1e-3   # Default variance (m/s^2)^2

        # Filter states (for Exponential Moving Average)
        self.filt_gx = 0.0
        self.filt_gy = 0.0
        self.filt_gz = 0.0
        self.filt_ax = 0.0
        self.filt_ay = 0.0
        self.filt_az = 0.0
        self.filter_initialized = False

        # ZUPT / Stationarity detection
        self.robot_is_stationary_ = True
        self.last_moving_time_ = self.get_clock().now()

        # Hardware connection state
        self.bus_ = None
        self.is_connected_ = False
        self.read_error_count_ = 0
        self.MAX_READ_ERRORS = 5

        # Initialize hardware
        self.init_hardware(calibrate=True)

        # ── Publishers & Subscribers ─────────────────────────────────────────
        self.imu_pub_ = self.create_publisher(
            Imu, "/imu/data_raw", qos_profile_sensor_data
        )

        if self.pub_temp_:
            self.temp_pub_ = self.create_publisher(
                Temperature, "/imu/temperature", 10
            )

        # Subscribe to wheel odometry to know when the robot is definitely at rest for ZUPT
        if self.stationary_zupt_:
            self.odom_sub_ = self.create_subscription(
                Odometry,
                "/myrobot_controller/odom",
                self._odom_feedback_cb,
                qos_profile_sensor_data,
            )

        # Pre-allocate IMU message
        self.imu_msg_ = Imu()
        self.imu_msg_.header.frame_id = self.frame_id_

        # Orientation: not provided (-1 tells EKF to ignore orientation field)
        self.imu_msg_.orientation_covariance[0] = -1.0

        # Timer for main read loop
        dt = 1.0 / max(self.rate_hz_, 10.0)
        self.timer_ = self.create_timer(dt, self._timer_callback)
        self.get_logger().info(f"MPU9265 Driver running at {self.rate_hz_:.1f} Hz.")

    # ── Hardware Init & Configuration ────────────────────────────────────────
    def init_hardware(self, calibrate: bool = False):
        if self.bus_ is not None:
            try:
                self.bus_.close()
            except Exception:
                pass
            self.bus_ = None

        try:
            self.bus_ = smbus2.SMBus(self.i2c_bus_num_)
            time.sleep(0.05)

            # Check WHO_AM_I
            who_am_i = self.bus_.read_byte_data(self.i2c_addr_, REG_WHO_AM_I)
            chip_name = {
                CHIP_MPU9250: "MPU-9250",
                CHIP_MPU9255: "MPU-9255",
                CHIP_MPU6500: "MPU-6500",
                CHIP_MPU6050: "MPU-6050",
            }.get(who_am_i, f"MPU-Compatible (ID: 0x{who_am_i:02X})")
            self.get_logger().info(f"Found IMU device: {chip_name} at I2C address 0x{self.i2c_addr_:02X}")

            # 1. Reset device
            self.bus_.write_byte_data(self.i2c_addr_, REG_PWR_MGMT_1, 0x80)
            time.sleep(0.1)

            # 2. Clock Source: Auto-select best available clock (PLL with X gyro)
            self.bus_.write_byte_data(self.i2c_addr_, REG_PWR_MGMT_1, 0x01)
            time.sleep(0.05)

            # 3. Enable all accelerometer and gyroscope axes
            self.bus_.write_byte_data(self.i2c_addr_, REG_PWR_MGMT_2, 0x00)

            # 4. Sample Rate Divider: 1kHz / (1 + 0) = 1kHz internal sample rate
            self.bus_.write_byte_data(self.i2c_addr_, REG_SMPLRT_DIV, 0x00)

            # 5. Configuration (DLPF = 3: Gyro bandwidth ~41 Hz, delay ~5.9 ms)
            # This cuts high-frequency motor vibration noise before ADC sampling!
            self.bus_.write_byte_data(self.i2c_addr_, REG_CONFIG, 0x03)

            # 6. Gyro Full Scale Range (bits [4:3])
            gyro_cfg = (self.gyro_fs_ & 0x03) << 3
            self.bus_.write_byte_data(self.i2c_addr_, REG_GYRO_CONFIG, gyro_cfg)

            # 7. Accel Full Scale Range (bits [4:3])
            accel_cfg = (self.accel_fs_ & 0x03) << 3
            self.bus_.write_byte_data(self.i2c_addr_, REG_ACCEL_CONFIG, accel_cfg)

            # 8. Accel DLPF (ACCEL_CONFIG_2: A_DLPF_CFG = 3, ~44.8 Hz bandwidth)
            # Available on MPU-6500 / 9250 / 9255 / 9265
            try:
                self.bus_.write_byte_data(self.i2c_addr_, REG_ACCEL_CONFIG2, 0x03)
            except Exception:
                pass

            # 9. Bypass Enable (allows direct host I2C access to internal AK8963 compass)
            self.bus_.write_byte_data(self.i2c_addr_, REG_INT_PIN_CFG, 0x02)

            self.is_connected_ = True

            if calibrate:
                self.get_logger().info("Calibrating IMU (Keep robot stationary)...")
                self.run_calibration()
                self.get_logger().info("IMU calibration finished successfully.")
            else:
                self.get_logger().info("IMU reconnected and configured.")

        except OSError as e:
            self.is_connected_ = False
            self.get_logger().error(f"Failed to initialize MPU9265 on bus {self.i2c_bus_num_}: {e}")

    # ── Calibration & Variance Estimation ────────────────────────────────────
    def run_calibration(self):
        """Collect samples, compute zero-rate bias and noise variance with outlier rejection."""
        accel_samples = []
        gyro_samples = []

        valid = 0
        attempts = 0
        max_attempts = self.cal_samples_ * 3

        while valid < self.cal_samples_ and attempts < max_attempts:
            attempts += 1
            raw = self._read_raw_burst()
            if raw is not None:
                accel_samples.append((raw[0], raw[1], raw[2]))
                gyro_samples.append((raw[3], raw[4], raw[5]))
                valid += 1
            time.sleep(0.003)

        if valid < 100:
            self.get_logger().error("Insufficient calibration samples! Using fallback biases.")
            return

        # Pass 1: Initial Mean
        n = float(len(gyro_samples))
        mean_gx = sum(s[0] for s in gyro_samples) / n
        mean_gy = sum(s[1] for s in gyro_samples) / n
        mean_gz = sum(s[2] for s in gyro_samples) / n

        mean_ax = sum(s[0] for s in accel_samples) / n
        mean_ay = sum(s[1] for s in accel_samples) / n
        mean_az = sum(s[2] for s in accel_samples) / n

        # Pass 2: Outlier Rejection (> 3 sigma) for honest zero-rate bias
        var_gz = sum((s[2] - mean_gz) ** 2 for s in gyro_samples) / n
        std_gz = math.sqrt(max(var_gz, 1.0))

        filtered_gz = [s[2] for s in gyro_samples if abs(s[2] - mean_gz) <= 3.0 * std_gz]
        if filtered_gz:
            mean_gz = sum(filtered_gz) / float(len(filtered_gz))
            var_gz = sum((s - mean_gz) ** 2 for s in filtered_gz) / float(len(filtered_gz))

        self.gyro_off_x = mean_gx
        self.gyro_off_y = mean_gy
        self.gyro_off_z = mean_gz

        # Accelerometer zero-bias (assuming level surface: Z = 1g)
        one_g_lsb = self.accel_scale_
        self.acc_off_x = mean_ax
        self.acc_off_y = mean_ay
        self.acc_off_z = mean_az - one_g_lsb

        # Convert gyro variance from LSB^2 to (rad/s)^2 for EKF
        scale_rad = (math.pi / 180.0) / self.gyro_scale_
        self.gyro_var_z = max(var_gz * (scale_rad ** 2), 1e-5)
        # Add slight margin for vibration during motion
        self.gyro_var_z = max(self.gyro_var_z * 4.0, 1e-4)

        self.get_logger().info(
            f"Offsets: Gyro Z bias={self.gyro_off_z:.1f} LSB "
            f"({self.gyro_off_z * scale_rad:.4f} rad/s), "
            f"Est Covariance={self.gyro_var_z:.2e} rad²/s²"
        )

    # ── Raw I2C Burst Read ───────────────────────────────────────────────────
    def _read_raw_burst(self) -> Optional[Tuple[int, int, int, int, int, int, int]]:
        """Burst read 14 bytes: Accel (6) + Temp (2) + Gyro (6)."""
        if self.bus_ is None or not self.is_connected_:
            return None
        try:
            data = self.bus_.read_i2c_block_data(self.i2c_addr_, REG_ACCEL_XOUT_H, 14)
            # Big-endian signed 16-bit integers
            ax, ay, az, temp, gx, gy, gz = struct.unpack(">hhhhhhh", bytes(data))
            return (ax, ay, az, gx, gy, gz, temp)
        except OSError:
            return None

    # ── Odometry Feedback (Stationary ZUPT) ───────────────────────────────────
    def _odom_feedback_cb(self, msg: Odometry):
        vx = abs(msg.twist.twist.linear.x)
        wz = abs(msg.twist.twist.angular.z)
        now = self.get_clock().now()

        # If wheels report essentially zero motion (< 0.01 m/s and < 0.02 rad/s)
        if vx < 0.01 and wz < 0.02:
            dt_still = (now - self.last_moving_time_).nanoseconds / 1e9
            if dt_still > 0.4:
                self.robot_is_stationary_ = True
        else:
            self.robot_is_stationary_ = False
            self.last_moving_time_ = now

    # ── Timer Loop: Read, Filter, Publish ─────────────────────────────────────
    def _timer_callback(self):
        if not self.is_connected_:
            self.init_hardware(calibrate=False)
            return

        burst = self._read_raw_burst()
        if burst is None:
            self.read_error_count_ += 1
            if self.read_error_count_ >= self.MAX_READ_ERRORS:
                self.get_logger().warn("I2C read failures exceeded limit — reconnecting...")
                self.is_connected_ = False
                self.read_error_count_ = 0
            return

        self.read_error_count_ = 0
        raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz, raw_temp = burst

        # 1. Bias Subtraction
        ax_lsb = raw_ax - self.acc_off_x
        ay_lsb = raw_ay - self.acc_off_y
        az_lsb = raw_az - self.acc_off_z
        gx_lsb = raw_gx - self.gyro_off_x
        gy_lsb = raw_gy - self.gyro_off_y
        gz_lsb = raw_gz - self.gyro_off_z

        # Dynamic Zero-Velocity Drift Tracking (nudge bias while confirmed stationary)
        if self.stationary_zupt_ and self.robot_is_stationary_:
            # Nudge bias slightly towards measured zero
            self.gyro_off_z += gz_lsb * 0.002

        # 2. Convert to Physical Units: m/s² and rad/s
        to_mps2 = GRAVITY / self.accel_scale_
        to_rads = (math.pi / 180.0) / self.gyro_scale_

        ax = ax_lsb * to_mps2
        ay = ay_lsb * to_mps2
        az = az_lsb * to_mps2
        gx = gx_lsb * to_rads
        gy = gy_lsb * to_rads
        gz = gz_lsb * to_rads

        # 3. Real-Time Filtering
        # Exponential Moving Average (1st-Order Low-Pass)
        if not self.filter_initialized:
            self.filt_ax, self.filt_ay, self.filt_az = ax, ay, az
            self.filt_gx, self.filt_gy, self.filt_gz = gx, gy, gz
            self.filter_initialized = True
        else:
            a = self.filter_alpha_
            inv_a = 1.0 - a
            self.filt_ax = a * ax + inv_a * self.filt_ax
            self.filt_ay = a * ay + inv_a * self.filt_ay
            self.filt_az = a * az + inv_a * self.filt_az
            self.filt_gx = a * gx + inv_a * self.filt_gx
            self.filt_gy = a * gy + inv_a * self.filt_gy
            self.filt_gz = a * gz + inv_a * self.filt_gz

        final_gz = self.filt_gz

        # 4. Deadband Filter
        # Clamps stationary jitter to zero so EKF heading doesn't wander while waiting
        if self.enable_deadband_:
            if abs(final_gz) < self.deadband_thresh_ and self.robot_is_stationary_:
                final_gz = 0.0

        # 5. Populate and Publish ROS 2 Imu Message
        now_msg = self.get_clock().now().to_msg()
        self.imu_msg_.header.stamp = now_msg

        self.imu_msg_.linear_acceleration.x = float(self.filt_ax)
        self.imu_msg_.linear_acceleration.y = float(self.filt_ay)
        self.imu_msg_.linear_acceleration.z = float(self.filt_az)

        self.imu_msg_.angular_velocity.x = float(self.filt_gx)
        self.imu_msg_.angular_velocity.y = float(self.filt_gy)
        self.imu_msg_.angular_velocity.z = float(final_gz)

        # Angular Velocity Covariance (diagonal)
        self.imu_msg_.angular_velocity_covariance[0] = 1e-4
        self.imu_msg_.angular_velocity_covariance[4] = 1e-4
        self.imu_msg_.angular_velocity_covariance[8] = float(self.gyro_var_z)

        # Linear Acceleration Covariance (diagonal)
        self.imu_msg_.linear_acceleration_covariance[0] = 1e-3
        self.imu_msg_.linear_acceleration_covariance[4] = 1e-3
        self.imu_msg_.linear_acceleration_covariance[8] = 1e-3

        self.imu_pub_.publish(self.imu_msg_)

        # Optional Temperature
        if self.pub_temp_:
            # MPU-9250 / MPU-6500 temp formula: ((TEMP_OUT - 21) / 333.87) + 21
            temp_c = ((raw_temp - 21) / 333.87) + 21.0
            t_msg = Temperature()
            t_msg.header.stamp = now_msg
            t_msg.header.frame_id = self.frame_id_
            t_msg.temperature = float(temp_c)
            self.temp_pub_.publish(t_msg)


def main(args=None):
    rclpy.init(args=args)
    driver = MPU9265Driver()
    try:
        rclpy.spin(driver)
    except KeyboardInterrupt:
        pass
    finally:
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
