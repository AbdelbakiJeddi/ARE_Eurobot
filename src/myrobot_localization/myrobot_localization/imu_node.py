#!/usr/bin/env python3
"""MPU6050 I2C driver node publishing calibrated readings on /imu/data_raw."""

import math
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import smbus2

DEVICE_ADDRESS = 0x68
REG_PWR_MGMT_1 = 0x6B
REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_INT_ENABLE = 0x38
REG_ACCEL_XOUT_H = 0x3B

ACCEL_SCALE = 16384.0  # LSB/g at +-2g
GYRO_SCALE = 131.0     # LSB/(deg/s) at +-250 deg/s
GRAVITY_MPS2 = 9.80665
DLPF_CFG = 3           # 44 Hz low-pass


class MPU6050Device:
    def __init__(
        self,
        bus: smbus2.SMBus,
        address: int = DEVICE_ADDRESS,
        dlpf_cfg: int = DLPF_CFG,
    ) -> None:
        self.bus = bus
        self.address = address
        self.dlpf_cfg = dlpf_cfg
        self.acc_off = (0, 0, 0)
        self.gyro_off = (0, 0, 0)

    def configure(self) -> None:
        self.bus.write_byte_data(self.address, REG_PWR_MGMT_1, 0x00)
        time.sleep(0.1)
        self.bus.write_byte_data(self.address, REG_SMPLRT_DIV, 0x00)
        self.bus.write_byte_data(self.address, REG_CONFIG, self.dlpf_cfg)
        self.bus.write_byte_data(self.address, REG_GYRO_CONFIG, 0x00)
        self.bus.write_byte_data(self.address, REG_ACCEL_CONFIG, 0x00)
        self.bus.write_byte_data(self.address, REG_INT_ENABLE, 0x01)

    def read_raw(self) -> tuple[int, int, int, int, int, int] | None:
        try:
            data = self.bus.read_i2c_block_data(self.address, REG_ACCEL_XOUT_H, 14)
            vals = struct.unpack(">hhhhhhh", bytes(data))
            return (vals[0], vals[1], vals[2], vals[4], vals[5], vals[6])
        except OSError:
            return None

    def calibrate(self, samples: int = 500, delay_sec: float = 0.005) -> bool:
        ax_s = ay_s = az_s = 0
        gx_s = gy_s = gz_s = 0
        valid = 0
        max_attempts = samples * 5

        for _ in range(max_attempts):
            if valid >= samples:
                break
            raw = self.read_raw()
            if raw is not None:
                ax_s += raw[0]
                ay_s += raw[1]
                az_s += raw[2]
                gx_s += raw[3]
                gy_s += raw[4]
                gz_s += raw[5]
                valid += 1
            time.sleep(delay_sec)

        if valid < samples:
            return False

        self.acc_off = (
            int(ax_s / valid),
            int(ay_s / valid),
            int(az_s / valid) - int(ACCEL_SCALE),
        )
        self.gyro_off = (
            int(gx_s / valid),
            int(gy_s / valid),
            int(gz_s / valid),
        )
        return True

    def read_scaled(
        self,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
        raw = self.read_raw()
        if raw is None:
            return None

        accel = (
            ((raw[0] - self.acc_off[0]) / ACCEL_SCALE) * GRAVITY_MPS2,
            ((raw[1] - self.acc_off[1]) / ACCEL_SCALE) * GRAVITY_MPS2,
            ((raw[2] - self.acc_off[2]) / ACCEL_SCALE) * GRAVITY_MPS2,
        )
        deg_to_rad = math.pi / 180.0
        gyro = (
            ((raw[3] - self.gyro_off[0]) / GYRO_SCALE) * deg_to_rad,
            ((raw[4] - self.gyro_off[1]) / GYRO_SCALE) * deg_to_rad,
            ((raw[5] - self.gyro_off[2]) / GYRO_SCALE) * deg_to_rad,
        )
        return (accel, gyro)


class ImuNode(Node):
    def __init__(self) -> None:
        super().__init__("imu_node")

        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", DEVICE_ADDRESS)
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("calibration_samples", 500)
        self.declare_parameter("frame_id", "imu_link")

        self.i2c_bus = int(self.get_parameter("i2c_bus").value)
        self.i2c_address = int(self.get_parameter("i2c_address").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.calibration_samples = int(
            self.get_parameter("calibration_samples").value
        )
        self.frame_id = str(self.get_parameter("frame_id").value)

        self._bus: smbus2.SMBus | None = None
        self._dev: MPU6050Device | None = None
        self._connected = False
        self._error_count = 0
        self._max_errors = 5

        self._pub = self.create_publisher(Imu, "/imu/data_raw", qos_profile_sensor_data)
        self._connect(calibrate=True)
        self.create_timer(1.0 / max(self.rate_hz, 1.0), self._tick)

    def _connect(self, calibrate: bool) -> None:
        self._close_bus()
        try:
            self._bus = smbus2.SMBus(self.i2c_bus)
            dev = MPU6050Device(self._bus, address=self.i2c_address)
            dev.configure()
            self._dev = dev
            self._connected = True
            self._error_count = 0

            if calibrate:
                self.get_logger().info(
                    f"MPU6050 initialized on i2c-{self.i2c_bus} — calibrating "
                    f"({self.calibration_samples} samples, keep robot still)..."
                )
                if not dev.calibrate(samples=self.calibration_samples):
                    self.get_logger().error("MPU6050 calibration failed — will retry")
                    self._connected = False
                    return
                self.get_logger().info("MPU6050 calibration complete.")
            else:
                self.get_logger().info("MPU6050 reconnected.")
        except OSError as exc:
            self.get_logger().error(f"MPU6050 init failed: {exc}")
            self._connected = False

    def _tick(self) -> None:
        if not self._connected or self._dev is None:
            self._connect(calibrate=True)
            return

        sample = self._dev.read_scaled()
        if sample is None:
            self._error_count += 1
            if self._error_count >= self._max_errors:
                self.get_logger().warn("MPU6050 I2C read failures — reconnecting...")
                self._connected = False
                self._error_count = 0
            return

        self._error_count = 0
        accel, gyro = sample

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = gyro[0]
        msg.angular_velocity.y = gyro[1]
        msg.angular_velocity.z = gyro[2]
        msg.angular_velocity_covariance[0] = 1e-4
        msg.angular_velocity_covariance[4] = 1e-4
        msg.angular_velocity_covariance[8] = 1e-4
        msg.linear_acceleration.x = accel[0]
        msg.linear_acceleration.y = accel[1]
        msg.linear_acceleration.z = accel[2]
        msg.linear_acceleration_covariance[0] = 1e-3
        msg.linear_acceleration_covariance[4] = 1e-3
        msg.linear_acceleration_covariance[8] = 1e-3
        self._pub.publish(msg)

    def _close_bus(self) -> None:
        if self._bus is not None:
            try:
                self._bus.close()
            except Exception:
                pass
            self._bus = None

    def destroy_node(self) -> bool:
        self._close_bus()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
