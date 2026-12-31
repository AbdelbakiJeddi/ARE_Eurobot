#!/usr/bin/env python3
"""Measures the stones in front of the robot on demand via /vision/measure_wall.

/vision/image shows the live picture with the tags drawn on it when something subscribes to it.
While nobody calls the service or listens to /vision/image, the node only keeps a reference to
the newest picture and spends no computing time on detection.
"""

import cv2
from myrobot_interfaces.srv import MeasureWall
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from myrobot_vision.camera_config import LENS_MODELS
from myrobot_vision.images import fill_ros_image, ros_image_to_gray
from myrobot_vision.tags import Lens, Tag, TagDetector, Wall, describe, draw, measure_wall

ROBOT_FRAME = "base_footprint"
_EXPECTED_DIST = dict(LENS_MODELS.values())


class VisionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_node")
        self.declare_parameter("image_timeout", 1.0)
        self._image_timeout = float(self.get_parameter("image_timeout").value)

        self._detector = TagDetector()
        self._info: CameraInfo | None = None
        self._latest_image: Image | None = None
        self._latest_image_ns: int | None = None
        self._mount = None  # where the camera sits, from the robot model
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)

        # Depth 1: when a picture takes too long, skip to the newest instead of falling behind
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._image_pub = self.create_publisher(Image, "/vision/image", 1)
        self.create_service(MeasureWall, "/vision/measure_wall", self._on_measure_wall)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_info, newest)
        self.create_subscription(Image, "/camera/image_raw", self._on_image, newest)

    def _on_info(self, msg: CameraInfo) -> None:
        self._info = msg

    def _find_mount(self, camera_frame: str) -> bool:
        if self._mount is None:
            try:
                pose = self._tf.lookup_transform(ROBOT_FRAME, camera_frame, Time()).transform
            except TransformException:
                return False
            q, t = pose.rotation, pose.translation
            # turn 2 acos(w) around (x, y, z)
            axis = np.array([q.x, q.y, q.z])
            angle = 2.0 * np.arctan2(np.linalg.norm(axis), q.w)
            axis /= max(np.linalg.norm(axis), 1e-12)
            self._mount = cv2.Rodrigues(axis * angle)[0], np.array([t.x, t.y, t.z])
            self._tf_listener.unregister()  # the camera does not move: stop reading /tf
        return True

    def _lens(self, camera_frame: str, width: int, height: int) -> tuple[Lens | None, str]:
        info = self._info
        if info is None or not np.isfinite(info.k).all() or info.k[0] == 0.0 or info.k[4] == 0.0 or info.k[8] == 0.0:
            return None, "the camera is not calibrated (tools/calibrate_camera.py)"
        if (info.width, info.height) != (width, height):
            return None, (
                f"calibration is for {info.width}x{info.height}, "
                f"but pictures are {width}x{height}"
            )
        model = info.distortion_model
        if model not in _EXPECTED_DIST:
            return None, f"unsupported distortion model '{model}'"
        if len(info.d) != _EXPECTED_DIST[model] or not np.isfinite(info.d).all():
            return None, (
                f"distortion model '{model}' expects {_EXPECTED_DIST[model]} finite coefficients, "
                f"got {len(info.d)}"
            )
        if not self._find_mount(camera_frame):
            return None, f"no transform {camera_frame} -> {ROBOT_FRAME}; is the robot model running?"
        return (
            Lens(np.array(info.k).reshape(3, 3), np.array(info.d), model, *self._mount),
            "",
        )

    def _measure_image(self, msg: Image) -> tuple[np.ndarray | None, list[Tag], Wall | None, str]:
        try:
            gray = ros_image_to_gray(msg)
        except ValueError as exc:
            return None, [], None, str(exc)

        tags = self._detector.detect(gray)
        lens, problem = self._lens(msg.header.frame_id, msg.width, msg.height)
        if lens is None:
            return gray, tags, None, problem
        try:
            wall = measure_wall(tags, lens)
        except cv2.error as exc:
            return gray, tags, None, f"OpenCV error while measuring wall: {exc}"
        return gray, tags, wall, ""

    def _on_image(self, msg: Image) -> None:
        self._latest_image = msg
        self._latest_image_ns = self.get_clock().now().nanoseconds

        if self._image_pub.get_subscription_count() == 0:
            return

        gray, tags, wall, problem = self._measure_image(msg)
        if gray is None:
            self.get_logger().error(problem, throttle_duration_sec=5.0)
            return
        if wall is None:
            self.get_logger().warn(f"Cannot measure stones: {problem}", throttle_duration_sec=5.0)
            text = "cannot measure"
        else:
            text = describe(wall)
        image = Image(header=msg.header)
        self._image_pub.publish(fill_ros_image(image, draw(gray, tags, text)))

    def _on_measure_wall(
        self, _request: MeasureWall.Request, response: MeasureWall.Response
    ) -> MeasureWall.Response:
        msg = self._latest_image
        if msg is None or self._latest_image_ns is None:
            response.success = False
            response.message = "no camera image received yet"
            return response

        age_sec = (self.get_clock().now().nanoseconds - self._latest_image_ns) * 1e-9
        if age_sec > self._image_timeout:
            response.success = False
            response.message = f"camera image is stale ({age_sec:.2f}s > {self._image_timeout:.2f}s)"
            return response

        _, _, wall, problem = self._measure_image(msg)
        if wall is None:
            response.success = False
            response.message = problem
            return response

        response.success = True
        response.message = describe(wall)
        response.header.stamp = msg.header.stamp
        response.header.frame_id = ROBOT_FRAME
        response.stones = wall.stones
        response.standing = wall.standing
        response.x = wall.x
        response.y = wall.y
        response.yaw = wall.yaw
        return response


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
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
