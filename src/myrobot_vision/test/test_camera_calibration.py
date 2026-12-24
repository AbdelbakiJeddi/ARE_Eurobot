"""Offline tests for the USB camera config and intrinsic calibration output."""

import importlib.util
import pathlib
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
SCRIPT_PATH = REPO_ROOT / "tools" / "calibrate_camera.py"


def _load_calibration_module():
    spec = importlib.util.spec_from_file_location("calibrate_camera", SCRIPT_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


calcam = _load_calibration_module()


def _sample_calibration():
    return calcam.CameraCalibration(
        image_width=640,
        image_height=480,
        camera_matrix=[
            [532.125, 0.0, 319.5],
            [0.0, 531.875, 241.25],
            [0.0, 0.0, 1.0],
        ],
        distortion=[0.12, -0.25, 0.0012, -0.0021, 0.03],
        rms=0.42,
        view_errors=[0.31, 0.55],
        views=15,
        board_cols=9,
        board_rows=6,
        square_size=0.025,
    )


class TestCameraInfoYaml(unittest.TestCase):
    def test_render_camera_info_yaml(self) -> None:
        calib = _sample_calibration()
        text = calcam.render_camera_info_yaml(
            calib,
            camera_name="usb_camera",
            generated_at="2026-12-23 12:00 UTC",
        )
        self.assertIn("RMS 0.4200 px", text)
        data = yaml.safe_load(text)

        self.assertEqual(data["image_width"], 640)
        self.assertEqual(data["image_height"], 480)
        self.assertEqual(data["camera_name"], "usb_camera")
        self.assertEqual(data["distortion_model"], "plumb_bob")
        self.assertEqual(data["camera_matrix"]["rows"], 3)
        self.assertEqual(data["camera_matrix"]["cols"], 3)
        self.assertEqual(
            data["camera_matrix"]["data"],
            [532.125, 0.0, 319.5, 0.0, 531.875, 241.25, 0.0, 0.0, 1.0],
        )
        self.assertEqual(
            data["distortion_coefficients"]["data"],
            [0.12, -0.25, 0.0012, -0.0021, 0.03],
        )
        self.assertEqual(
            data["rectification_matrix"]["data"],
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        )
        self.assertEqual(
            data["projection_matrix"]["data"],
            [532.125, 0.0, 319.5, 0.0, 0.0, 531.875, 241.25, 0.0, 0.0, 0.0, 1.0, 0.0],
        )

    def test_distortion_is_padded_to_five_coefficients(self) -> None:
        calib = _sample_calibration()
        calib.distortion = [0.1, -0.05]
        data = yaml.safe_load(calcam.render_camera_info_yaml(calib))
        self.assertEqual(
            data["distortion_coefficients"]["data"],
            [0.1, -0.05, 0.0, 0.0, 0.0],
        )

    def test_invalid_matrix_rejected(self) -> None:
        calib = _sample_calibration()
        calib.camera_matrix = [[1.0, 0.0], [0.0, 1.0]]
        with self.assertRaises(ValueError):
            calcam.render_camera_info_yaml(calib)

    def test_write_calibration_yaml(self) -> None:
        calib = _sample_calibration()
        with tempfile.TemporaryDirectory() as tmp:
            out = pathlib.Path(tmp) / "nested" / "camera_calibration.yaml"
            calcam.write_calibration_yaml(out, calib)
            self.assertTrue(out.is_file())
            data = yaml.safe_load(out.read_text(encoding="utf-8"))
        self.assertEqual(data["image_width"], 640)
        self.assertEqual(data["camera_name"], "usb_camera")


class TestCameraDescriptionAndConfig(unittest.TestCase):
    def test_camera_frames_in_xacro(self) -> None:
        xacro_path = (
            REPO_ROOT
            / "src"
            / "myrobot_description"
            / "urdf"
            / "robot"
            / "camera.xacro"
        )
        root = ET.parse(xacro_path).getroot()
        links = {el.attrib["name"] for el in root.findall("link")}
        joints = {el.attrib["name"]: el for el in root.findall("joint")}
        self.assertEqual(links, {"camera_link", "camera_optical_frame"})
        self.assertEqual(joints["camera_joint"].find("parent").attrib["link"], "base_link")
        self.assertEqual(joints["camera_optical_joint"].find("parent").attrib["link"], "camera_link")
        self.assertEqual(joints["camera_optical_joint"].find("child").attrib["link"], "camera_optical_frame")

        robot_xacro = xacro_path.with_name("my_robot.urdf.xacro")
        self.assertIn('filename="camera.xacro"', robot_xacro.read_text(encoding="utf-8"))

    def test_camera_params_match_optical_frame(self) -> None:
        cfg_path = (
            REPO_ROOT
            / "src"
            / "myrobot_vision"
            / "config"
            / "camera.yaml"
        )
        cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
        params = cfg["camera"]["v4l2_camera"]["ros__parameters"]
        self.assertEqual(params["camera_frame_id"], "camera_optical_frame")
        self.assertEqual(params["image_size"], [640, 480])
        self.assertEqual(params["video_device"], "/dev/video0")


if __name__ == "__main__":
    unittest.main()
