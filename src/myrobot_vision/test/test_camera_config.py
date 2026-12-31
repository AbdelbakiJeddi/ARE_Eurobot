"""Offline tests for cameras.yaml: any camera can be added and chosen by name."""

import pathlib
import sys
import tempfile
import unittest

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from myrobot_vision.camera_config import (  # noqa: E402
    CameraConfigError,
    calibration_path,
    driver_node,
    load_camera,
)

SHIPPED = PACKAGE / "config" / "cameras.yaml"

TWO_CAMERAS = """
active: front
cameras:
  front:
    driver: v4l2
    device: /dev/video2
    image_size: [1280, 720]
    params: {pixel_format: YUYV}
    controls: {focus_automatic_continuous: false}
  csi:
    driver: libcamera
    device: 0
    image_size: [2304, 1296]
    lens: wide
    controls: {AfMode: 0, LensPosition: 2.0}
"""


class TestCameraConfig(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.file = pathlib.Path(tmp.name) / "cameras.yaml"
        self.file.write_text(TWO_CAMERAS, encoding="utf-8")

    def _load_changed(self, old: str, new: str, name: str = "front"):
        self.file.write_text(TWO_CAMERAS.replace(old, new), encoding="utf-8")
        return load_camera(self.file, name)

    def test_active_camera_is_the_default(self) -> None:
        self.assertEqual(load_camera(self.file).name, "front")
        self.assertEqual(load_camera(self.file, "").name, "front")
        self.assertEqual(load_camera(self.file, "csi").name, "csi")

    def test_lens_is_standard_unless_given(self) -> None:
        self.assertEqual(load_camera(self.file, "front").lens, "standard")
        self.assertEqual(load_camera(self.file, "csi").lens, "wide")

    def test_unknown_camera_lists_the_known_ones(self) -> None:
        with self.assertRaisesRegex(CameraConfigError, "nope.*csi.*front"):
            load_camera(self.file, "nope")

    def test_mistakes_are_named(self) -> None:
        for old, new, message in (
            ("driver: v4l2", "driver: magic", "driver"),
            ("[1280, 720]", "[1280]", "image_size"),
            ("[1280, 720]", "[1280, 0]", "image_size"),
            ("device: /dev/video2", "lens: round", "lens"),
            ("params:", "parms:", "parms"),
            ("device: /dev/video2", "", "device"),
        ):
            with self.subTest(new=new), self.assertRaisesRegex(CameraConfigError, message):
                self._load_changed(old, new)

    def test_each_camera_and_size_has_its_own_calibration(self) -> None:
        front = load_camera(self.file, "front")
        csi = load_camera(self.file, "csi")
        smaller = self._load_changed("[1280, 720]", "[640, 480]")
        paths = {calibration_path(self.file, c) for c in (front, csi, smaller)}
        self.assertEqual(len(paths), 3)
        self.assertEqual(
            calibration_path(self.file, front),
            self.file.parent / "calibration" / "front_1280x720.yaml",
        )

    def test_both_drivers_use_the_same_topics_and_frame(self) -> None:
        v4l2 = driver_node(load_camera(self.file, "front"), "file:///a.yaml")
        self.assertEqual((v4l2["package"], v4l2["namespace"]), ("v4l2_camera", "camera"))
        self.assertEqual(v4l2["parameters"], {
            "video_device": "/dev/video2",
            "image_size": [1280, 720],
            "camera_frame_id": "camera_optical_frame",
            "camera_info_url": "file:///a.yaml",
            "pixel_format": "YUYV",
            "focus_automatic_continuous": False,
        })

        # camera_ros publishes on ~/image_raw, so the node name makes the topic /camera/image_raw
        csi = driver_node(load_camera(self.file, "csi"), "")
        self.assertEqual((csi["package"], csi["name"], csi["namespace"]), ("camera_ros", "camera", ""))
        self.assertEqual(csi["parameters"], {
            "camera": 0,
            "width": 2304,
            "height": 1296,
            "frame_id": "camera_optical_frame",
            "camera_info_url": "",
            "AfMode": 0,
            "LensPosition": 2.0,
        })

    def test_every_shipped_camera_loads(self) -> None:
        import yaml
        names = yaml.safe_load(SHIPPED.read_text(encoding="utf-8"))["cameras"]
        for name in [None, *names]:
            with self.subTest(name=name):
                driver_node(load_camera(SHIPPED, name), "")


if __name__ == "__main__":
    unittest.main()
