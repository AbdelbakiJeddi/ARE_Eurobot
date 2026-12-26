#!/usr/bin/env python3
"""Finds ArUco tags: /camera/image_raw -> /vision/tags, and /vision/tags_image to look at."""

import os

from ament_index_python.packages import get_package_share_directory
import cv2
from myrobot_interfaces.msg import Tag, TagArray
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from myrobot_vision.images import fill_ros_image, ros_image_to_bgr
from myrobot_vision.tag_detector import TagDetector, load_tags


class TagDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("tag_detector_node")
        default_file = os.path.join(
            get_package_share_directory("myrobot_vision"), "config", "tags.yaml")
        self.declare_parameter("tags_file", default_file)
        self.detector = TagDetector(load_tags(str(self.get_parameter("tags_file").value)))

        # Depth 1: when a picture takes too long, skip to the newest instead of falling behind
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._tags_pub = self.create_publisher(TagArray, "/vision/tags", 10)
        self._image_pub = self.create_publisher(Image, "/vision/tags_image", 1)
        self.create_subscription(Image, "/camera/image_raw", self._on_image, newest)
        self.get_logger().info(
            f"tag_detector_node ready, looking for tags {sorted(self.detector.tags.kinds)}")

    def _on_image(self, msg: Image) -> None:
        try:
            frame = ros_image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return

        tags = self.detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        out = TagArray()
        out.header = msg.header
        for tag in tags:
            item = Tag()
            item.id = tag.id
            item.kind = tag.kind
            item.size = tag.size
            item.corners = [float(v) for v in tag.corners.ravel()]
            out.tags.append(item)
        self._tags_pub.publish(out)

        if self._image_pub.get_subscription_count() > 0:
            image = Image()
            image.header = msg.header
            self._image_pub.publish(fill_ros_image(image, self.detector.draw(frame, tags)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TagDetectorNode()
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
