#!/usr/bin/env python3
"""2D localization node: fuses /wheel/odom + /imu/data_raw (+ /pose_anchor) into /odom and TF."""

import math

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from myrobot_interfaces.srv import ResetPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from myrobot_localization.fusion import (
    LocalizationFusion,
    yaw_to_quaternion,
)


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class LocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__("localization_node")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("imu_timeout", 0.25)
        self.declare_parameter("gyro_bias", 0.0)
        self.declare_parameter("xy_std_per_m", 0.03)
        self.declare_parameter("xy_std_floor", 0.002)
        self.declare_parameter("yaw_std_gyro_bias", 0.015)
        self.declare_parameter("yaw_std_per_rad", 0.01)
        self.declare_parameter("yaw_std_wheel_per_rad", 0.08)
        self.declare_parameter("anchor_mahalanobis_gate", 11.34)

        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.anchor_gate = float(self.get_parameter("anchor_mahalanobis_gate").value)

        self.fusion = LocalizationFusion(
            imu_timeout=float(self.get_parameter("imu_timeout").value),
            gyro_bias=float(self.get_parameter("gyro_bias").value),
            xy_std_per_m=float(self.get_parameter("xy_std_per_m").value),
            xy_std_floor=float(self.get_parameter("xy_std_floor").value),
            yaw_std_gyro_bias=float(self.get_parameter("yaw_std_gyro_bias").value),
            yaw_std_per_rad=float(self.get_parameter("yaw_std_per_rad").value),
            yaw_std_wheel_per_rad=float(self.get_parameter("yaw_std_wheel_per_rad").value),
        )
        self._last_v = 0.0
        self._last_w = 0.0
        self._warned_no_imu = False

        self._odom_pub = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self._tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data_raw", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            PoseWithCovarianceStamped, "/pose_anchor", self._on_pose_anchor, 10
        )
        self.create_service(ResetPose, "/localization/reset_pose", self._on_reset_pose)

        self.get_logger().info("localization_node ready (2D EKF: wheel odom + gyro Z).")

    def _on_imu(self, msg: Imu) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        if stamp_sec <= 0.0:
            stamp_sec = self.get_clock().now().nanoseconds * 1e-9
        self.fusion.on_imu(float(msg.angular_velocity.z), stamp_sec)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        if stamp_sec <= 0.0:
            stamp_sec = self.get_clock().now().nanoseconds * 1e-9

        p = msg.pose.pose.position
        yaw_w = _yaw_from_quat(msg.pose.pose.orientation)
        v_w = float(msg.twist.twist.linear.x)
        w_w = float(msg.twist.twist.angular.z)

        fused = self.fusion.on_wheel_odom(p.x, p.y, yaw_w, v_w, w_w, stamp_sec)
        if fused is None:
            return

        if not fused.used_gyro and not self._warned_no_imu:
            self.get_logger().warn(
                "IMU data not yet arriving — falling back to wheel yaw until /imu/data_raw is up."
            )
            self._warned_no_imu = True
        elif fused.used_gyro and self._warned_no_imu:
            self.get_logger().info("IMU active — gyro Z heading fusion online.")
            self._warned_no_imu = False

        self._last_v = fused.v
        self._last_w = fused.w
        self._publish_odom(msg.header.stamp)

    def _on_pose_anchor(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        cov = msg.pose.covariance
        std_x = math.sqrt(max(cov[0], 1e-6))
        std_y = math.sqrt(max(cov[7], 1e-6))
        std_xy = 0.5 * (std_x + std_y)
        std_yaw = math.sqrt(max(cov[35], 1e-6))

        accepted = self.fusion.on_pose_anchor(
            x=p.x,
            y=p.y,
            yaw=_yaw_from_quat(msg.pose.pose.orientation),
            std_xy=std_xy,
            std_yaw=std_yaw,
            mahalanobis_gate=self.anchor_gate,
        )
        if not accepted:
            self.get_logger().warn(
                f"Rejected outlier pose anchor ({p.x:.2f}, {p.y:.2f})",
                throttle_duration_sec=2.0,
            )

    def _on_reset_pose(
        self, request: ResetPose.Request, response: ResetPose.Response
    ) -> ResetPose.Response:
        self.fusion.reset_pose(x=request.x, y=request.y, yaw=request.yaw)
        stamp = self.get_clock().now().to_msg()
        self._publish_odom(stamp)
        response.success = True
        response.message = f"Pose reset to ({request.x:.3f}, {request.y:.3f}, {math.degrees(request.yaw):.1f} deg)"
        self.get_logger().info(response.message)
        return response

    def _publish_odom(self, stamp) -> None:
        x = self.fusion.ekf.x
        y = self.fusion.ekf.y
        yaw = self.fusion.ekf.yaw
        qx, qy, qz, qw = yaw_to_quaternion(yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        P = self.fusion.ekf.P
        odom.pose.covariance[0] = P[0][0]
        odom.pose.covariance[1] = P[0][1]
        odom.pose.covariance[5] = P[0][2]
        odom.pose.covariance[6] = P[1][0]
        odom.pose.covariance[7] = P[1][1]
        odom.pose.covariance[11] = P[1][2]
        odom.pose.covariance[30] = P[2][0]
        odom.pose.covariance[31] = P[2][1]
        odom.pose.covariance[35] = P[2][2]

        odom.twist.twist.linear.x = self._last_v
        odom.twist.twist.angular.z = self._last_w
        self._odom_pub.publish(odom)

        if self._tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LocalizationNode()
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
