#!/usr/bin/env python3
"""Serial motor driver node: /cmd_vel to the MCU, encoder feedback to /wheel/odom."""

import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import serial

from myrobot_hardware.kinematics import (
    DEFAULT_TICKS_PER_REV,
    DEFAULT_WHEEL_RADIUS,
    DEFAULT_WHEEL_SEPARATION,
    EncoderReading,
    WheelOdometry,
    format_wheel_command,
    parse_feedback_line,
    parse_tuning_line,
    twist_to_wheel_velocities,
    yaw_to_quaternion,
)


class BaseNode(Node):
    def __init__(self) -> None:
        super().__init__("base_node")

        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("wheel_radius", DEFAULT_WHEEL_RADIUS)
        self.declare_parameter("wheel_separation", DEFAULT_WHEEL_SEPARATION)
        self.declare_parameter("ticks_per_rev", DEFAULT_TICKS_PER_REV)
        self.declare_parameter("max_linear_vel", 2.0)
        self.declare_parameter("max_angular_vel", 5.0)
        self.declare_parameter("max_wheel_vel", 20.0)
        self.declare_parameter("cmd_vel_timeout", 0.5)
        self.declare_parameter("tx_rate_hz", 50.0)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_joint_states", True)
        self.declare_parameter("tuning", False)

        self.port = str(self.get_parameter("port").value)
        self.baud = int(self.get_parameter("baud").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.wheel_separation = float(self.get_parameter("wheel_separation").value)
        self.ticks_per_rev = float(self.get_parameter("ticks_per_rev").value)
        self.max_linear_vel = float(self.get_parameter("max_linear_vel").value)
        self.max_angular_vel = float(self.get_parameter("max_angular_vel").value)
        self.max_wheel_vel = float(self.get_parameter("max_wheel_vel").value)
        self.cmd_vel_timeout = float(self.get_parameter("cmd_vel_timeout").value)
        self.tx_rate_hz = float(self.get_parameter("tx_rate_hz").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.publish_joint_states = bool(
            self.get_parameter("publish_joint_states").value
        )

        self.odom = WheelOdometry(
            wheel_radius=self.wheel_radius,
            wheel_separation=self.wheel_separation,
            ticks_per_rev=self.ticks_per_rev,
        )

        self._ser: serial.Serial | None = None
        self._rx_buf = ""
        self._last_reconnect_attempt = 0.0

        self._target_v = 0.0
        self._target_w = 0.0
        self._last_cmd_time: float | None = None
        self._last_rx_time: float | None = None
        self._timeout_warned = False

        self._odom_pub = self.create_publisher(
            Odometry, "/wheel/odom", qos_profile_sensor_data
        )
        self._joint_pub = (
            self.create_publisher(JointState, "/joint_states", 10)
            if self.publish_joint_states
            else None
        )
        self._cmd_sub = self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self._tuning_pub = None
        if self.get_parameter("tuning").value:
            self._tuning_pub = self.create_publisher(String, "/tuning/log", 50)
            self.create_subscription(String, "/tuning/set", self._on_tuning_set, 10)

        self._connect_serial()
        self.create_timer(1.0 / max(self.tx_rate_hz, 1.0), self._tick)

        self.get_logger().info(
            f"base_node ready (port={self.port}, R={self.wheel_radius:.4f}m, "
            f"L={self.wheel_separation:.4f}m, {self.ticks_per_rev:.0f} ticks/rev)"
        )

    def _connect_serial(self) -> None:
        self._last_reconnect_attempt = time.monotonic()
        try:
            self._ser = serial.Serial(
                self.port,
                self.baud,
                timeout=0.0,
                write_timeout=0.05,
            )
            time.sleep(0.2)
            self._ser.reset_input_buffer()
            self._rx_buf = ""
            self.get_logger().info(f"Connected to motor controller on {self.port}")
        except serial.SerialException as exc:
            self._ser = None
            self.get_logger().error(f"Failed to open {self.port}: {exc}")

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._target_v = float(msg.linear.x)
        self._target_w = float(msg.angular.z)
        self._last_cmd_time = time.monotonic()
        self._timeout_warned = False

    def _on_tuning_set(self, msg: String) -> None:
        if self._ser is not None and self._ser.is_open:
            self._write_serial(msg.data)

    def _tick(self) -> None:
        now = time.monotonic()

        if self._ser is None or not self._ser.is_open:
            if now - self._last_reconnect_attempt >= 2.0:
                self._connect_serial()
            return

        if (
            self._last_cmd_time is None
            or (now - self._last_cmd_time) > self.cmd_vel_timeout
        ):
            v_cmd, w_cmd = 0.0, 0.0
            if self._last_cmd_time is not None and not self._timeout_warned:
                self.get_logger().warn(
                    f"/cmd_vel stale (>{self.cmd_vel_timeout:.2f}s) — stopping motors"
                )
                self._timeout_warned = True
        else:
            v_cmd, w_cmd = self._target_v, self._target_w

        left_cmd, right_cmd = twist_to_wheel_velocities(
            v_cmd,
            w_cmd,
            wheel_radius=self.wheel_radius,
            wheel_separation=self.wheel_separation,
            max_linear_vel=self.max_linear_vel,
            max_angular_vel=self.max_angular_vel,
            max_wheel_vel=self.max_wheel_vel,
        )
        self._write_serial(format_wheel_command(left_cmd, right_cmd))

        dt = (now - self._last_rx_time) if self._last_rx_time is not None else (1.0 / self.tx_rate_hz)
        reading = self._drain_serial()
        if reading is not None:
            self._last_rx_time = now
            x, y, yaw, v_meas, w_meas = self.odom.update(reading)
            if self.odom.restarted:
                self.get_logger().warn("Motor board restarted: position kept")
            self._publish_odom(x, y, yaw, v_meas, w_meas)
            if self._joint_pub is not None:
                self._publish_joints(reading, dt)

    def _write_serial(self, payload: str) -> None:
        assert self._ser is not None
        try:
            self._ser.write(payload.encode("ascii"))
        except serial.SerialException as exc:
            self.get_logger().error(f"Serial write failed: {exc}")
            self._close_serial()

    def _drain_serial(self) -> EncoderReading | None:
        assert self._ser is not None
        latest: EncoderReading | None = None
        try:
            waiting = self._ser.in_waiting
            if waiting <= 0:
                return None
            chunk = self._ser.read(waiting).decode("ascii", errors="ignore")
        except serial.SerialException as exc:
            self.get_logger().error(f"Serial read failed: {exc}")
            self._close_serial()
            return None

        self._rx_buf += chunk
        if len(self._rx_buf) > 1024:
            self._rx_buf = self._rx_buf[-256:]

        while "\n" in self._rx_buf:
            line, self._rx_buf = self._rx_buf.split("\n", 1)
            parsed = parse_feedback_line(line, self.ticks_per_rev)
            if parsed is not None:
                latest = parsed
            elif self._tuning_pub is not None and parse_tuning_line(line) is not None:
                self._tuning_pub.publish(String(data=line))

        return latest

    def _publish_odom(
        self, x: float, y: float, yaw: float, v: float, w: float
    ) -> None:
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame

        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w

        self._odom_pub.publish(msg)

    def _publish_joints(self, reading: EncoderReading, dt: float) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["left_wheel_joint", "right_wheel_joint"]
        msg.position = [reading.left_rad, reading.right_rad]
        msg.velocity = [reading.left_vel, reading.right_vel]
        self._joint_pub.publish(msg)

    def _close_serial(self) -> None:
        if self._ser is None:
            return
        try:
            if self._ser.is_open:
                self._ser.write(b"L:0.000,R:0.000\n")
                self._ser.close()
        except Exception:
            pass
        finally:
            self._ser = None

    def destroy_node(self) -> bool:
        self._close_serial()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = BaseNode()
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
