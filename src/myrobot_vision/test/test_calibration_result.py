"""Calibrate made-up cameras whose true values are known. Needs OpenCV."""

import contextlib
import importlib.util
import io
import pathlib
import sys
import tempfile
import types
import unittest
from unittest import mock

import numpy as np
import yaml

try:
    import cv2
except ImportError:
    cv2 = None
else:
    cv2.setNumThreads(1)  # these small fits get slower, not faster, with many threads

SCRIPT = pathlib.Path(__file__).resolve().parents[3] / "tools" / "calibrate_camera.py"
spec = importlib.util.spec_from_file_location("calibrate_camera_result", SCRIPT)
calcam = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = calcam
spec.loader.exec_module(calcam)

from myrobot_vision import images  # noqa: E402  (the tool adds the package to the path)

COLS, ROWS, SQUARE = 9, 6, 0.025
# lens: (width, height, focal length, true distortion)
CAMERAS = {
    "standard": (640, 480, 530.0, [0.10, -0.22, 0.001, -0.002, 0.0]),
    "wide": (2304, 1296, 933.0, [0.30, 0.05, 0.0003, -0.0002, 0.002, 0.62, 0.11, 0.006]),
    "fisheye": (1280, 960, 420.0, [0.03, -0.01, 0.004, -0.001]),
}


def true_matrix(lens):
    width, height, f, _ = CAMERAS[lens]
    return np.array([[f, 0, width / 2 + 6], [0, f, height / 2 - 4], [0, 0, 1.0]])


def board():
    points = np.zeros((COLS * ROWS, 3))
    points[:, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2) * SQUARE
    return points


def project(lens, points, rvec, tvec):
    k, d = true_matrix(lens), np.array(CAMERAS[lens][3])
    if lens == "fisheye":
        out, _ = cv2.fisheye.projectPoints(points.reshape(1, -1, 3), rvec, tvec, k, d)
    else:
        out, _ = cv2.projectPoints(points, rvec, tvec, k, d)
    return out.reshape(-1, 2)


def views(lens, tilt_deg=35.0, spread=1.0, count=24, noise=0.1, seed=4):
    """Board corners as this camera would see them.

    With spread=1 the board visits every part of the picture in turn, as the tool asks for.
    """
    rng = np.random.default_rng(seed)
    width, height, f, _ = CAMERAS[lens]
    out = []
    parts = calcam.empty_cells([], (width, height))
    if lens == "fisheye":
        parts = [p for p in parts if p not in calcam.CORNERS]
    centre = board().mean(0)
    for _ in range(20000):
        if len(out) == count:
            return out
        rvec = np.radians(rng.uniform(-tilt_deg, tilt_deg, 3))
        z = rng.uniform(0.6, 1.3) * f * 0.2 / (0.4 * width)
        side = spread * z * np.array([width, height]) / (2 * f)
        middle = np.array([*rng.uniform(-side, side), z])
        tvec = middle - cv2.Rodrigues(rvec)[0] @ centre
        pts = project(lens, board(), rvec, tvec)
        wanted = parts[len(out) % len(parts)]
        if spread >= 1 and wanted in calcam.empty_cells([pts], (width, height)):
            continue
        if (pts > 8).all() and (pts < np.array([width, height]) - 8).all():
            out.append((pts + rng.normal(0, noise, pts.shape)).astype(np.float32).reshape(-1, 1, 2))
    raise AssertionError("could not place the board")


def calibrate(lens, corner_views):
    return calcam.calibrate_from_corners(
        cv2, corner_views, CAMERAS[lens][:2], COLS, ROWS, SQUARE, lens=lens)


@unittest.skipIf(cv2 is None, "OpenCV not installed")
class TestCalibrationResult(unittest.TestCase):
    def test_every_lens_type_finds_the_true_camera(self) -> None:
        for lens in CAMERAS:
            for seed in range(5):
                self._check_lens(lens, seed)

    def _check_lens(self, lens: str, seed: int) -> None:
        with self.subTest(lens=lens, seed=seed):
            corner_views = views(lens, seed=seed)
            calib = calibrate(lens, corner_views)
            k, true = np.array(calib.camera_matrix), true_matrix(lens)
            self.assertLess(calib.rms, 0.25)
            self.assertLess(abs(k[0, 0] / true[0, 0] - 1), 0.01)
            self.assertLess(abs(k[1, 1] / true[1, 1] - 1), 0.01)
            self.assertLess(abs(k[0, 2] - true[0, 2]), 0.01 * CAMERAS[lens][0])
            self.assertEqual(calcam.find_problems(calib, corner_views), [])

            saved = yaml.safe_load(calcam.render_camera_info_yaml(calib))
            model, count = {"standard": ("plumb_bob", 5), "wide": ("rational_polynomial", 8),
                            "fisheye": ("equidistant", 4)}[lens]
            self.assertEqual(saved["distortion_model"], model)
            self.assertEqual(saved["distortion_coefficients"]["cols"], count)
            self.assertEqual(len(saved["distortion_coefficients"]["data"]), count)

    def test_board_only_in_the_middle_is_refused(self) -> None:
        corner_views = views("wide", spread=0.15)
        problems = calcam.find_problems(calibrate("wide", corner_views), corner_views)
        self.assertTrue(any("top left" in p for p in problems), problems)

    def test_board_never_tilted_is_refused(self) -> None:
        corner_views = views("standard", tilt_deg=4.0)
        problems = calcam.find_problems(calibrate("standard", corner_views), corner_views)
        self.assertTrue(any("tilt" in p for p in problems), problems)

    def test_wrong_lens_type_is_refused(self) -> None:
        corner_views = views("fisheye")
        calib = calcam.calibrate_from_corners(
            cv2, corner_views, CAMERAS["fisheye"][:2], COLS, ROWS, SQUARE, lens="standard")
        problems = calcam.find_problems(calib, corner_views)
        self.assertTrue(any("lens" in p for p in problems), problems)

    def test_same_view_twice_does_not_count(self) -> None:
        first, second = views("standard")[:2]
        self.assertFalse(calcam.is_new_view(first + 1.0, [first], 640))
        self.assertTrue(calcam.is_new_view(second, [first], 640))
        self.assertTrue(calcam.is_new_view(first, [], 640))


@unittest.skipIf(cv2 is None, "OpenCV not installed")
class TestWholeTool(unittest.TestCase):
    """Run the command itself on drawn pictures of a board."""

    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = pathlib.Path(tmp.name)
        self.config = self.dir / "cameras.yaml"
        self.config.write_text(
            "active: test_cam\ncameras:\n  test_cam: "
            "{driver: v4l2, device: /dev/null, image_size: [640, 480]}\n", encoding="utf-8")
        self.result = self.dir / "calibration" / "test_cam_640x480.yaml"
        self.images = self.dir / "images"
        self.images.mkdir()

    def _draw(self, tilt_deg=30.0, count=16, spread=0.9) -> None:
        px = 40
        pattern = np.full(((ROWS + 3) * px, (COLS + 3) * px), 255, np.uint8)
        for r in range(ROWS + 1):
            for c in range(COLS + 1):
                if (r + c) % 2 == 0:
                    pattern[(r + 1) * px:(r + 2) * px, (c + 1) * px:(c + 2) * px] = 0
        corners = [(0, 0), (COLS - 1, 0), (COLS - 1, ROWS - 1), (0, ROWS - 1)]
        source = np.float32([((c + 2) * px - 0.5, (r + 2) * px - 0.5) for c, r in corners])
        picks = [r * COLS + c for c, r in corners]
        CAMERAS["flat"] = (640, 480, 530.0, [0.0] * 5)
        self.addCleanup(CAMERAS.pop, "flat")
        for i, view in enumerate(views("flat", tilt_deg, spread, count, noise=0.0)):
            h = cv2.getPerspectiveTransform(source, view.reshape(-1, 2)[picks].astype(np.float32))
            image = cv2.warpPerspective(pattern, h, (640, 480), flags=cv2.INTER_AREA, borderValue=255)
            cv2.imwrite(str(self.images / f"{i:02d}.png"), cv2.GaussianBlur(image, (3, 3), 0))

    def _run(self, *extra: str) -> tuple[int, str]:
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = calcam.main(["--config", str(self.config), "--images", str(self.images), *extra])
        return code, out.getvalue()

    def test_good_pictures_are_saved_under_the_camera_name(self) -> None:
        self._draw()
        code, text = self._run()
        self.assertEqual(code, 0, text)
        saved = yaml.safe_load(self.result.read_text(encoding="utf-8"))
        self.assertEqual(saved["camera_name"], "test_cam")
        self.assertAlmostEqual(saved["camera_matrix"]["data"][0], 530.0, delta=6.0)

    def test_poor_result_keeps_the_old_file_unless_forced(self) -> None:
        self._draw(tilt_deg=3.0, spread=0.1, count=12)
        self.result.parent.mkdir()
        self.result.write_text("old", encoding="utf-8")
        code, text = self._run()
        self.assertEqual(code, 1)
        self.assertIn("Not saved", text)
        self.assertEqual(self.result.read_text(encoding="utf-8"), "old")
        self.assertEqual(self._run("--force")[0], 0)
        self.assertNotEqual(self.result.read_text(encoding="utf-8"), "old")

    def test_live_capture_skips_repeated_views(self) -> None:
        self._draw(count=12)
        frames = [cv2.imread(str(p)) for p in sorted(self.images.iterdir())]
        shown = iter([f for frame in frames for f in (frame, frame, frame)])
        source = types.SimpleNamespace(read=lambda: next(shown), close=lambda: None)
        out = io.StringIO()
        with mock.patch.object(calcam, "DeviceSource", lambda *_: source), \
                contextlib.redirect_stdout(out):
            code = calcam.main(["--config", str(self.config), "--auto", "--no-display",
                                "--samples", "12", "--interval", "0.001"])
        self.assertEqual(code, 0, out.getvalue())
        self.assertIn("Captured view 12/12", out.getvalue())
        self.assertRaises(StopIteration, lambda: [next(shown) for _ in range(3)])
        self.assertTrue(self.result.is_file())

    def test_pictures_of_another_size_are_refused(self) -> None:
        cv2.imwrite(str(self.images / "a.png"), np.zeros((720, 1280), np.uint8))
        with self.assertRaisesRegex(SystemExit, "1280x720.*640x480"):
            self._run()


class TestRosPictures(unittest.TestCase):
    def test_common_encodings_become_bgr(self) -> None:
        bgr = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
        alpha = np.dstack([bgr, np.full((2, 3), 255, np.uint8)])
        for encoding, data in (("bgr8", bgr), ("rgb8", bgr[..., ::-1]), ("bgra8", alpha),
                               ("rgba8", alpha[..., [2, 1, 0, 3]])):
            with self.subTest(encoding=encoding):
                rows = data.reshape(2, -1)
                padded = np.hstack([rows, np.zeros((2, 4), np.uint8)])  # drivers may pad each row
                msg = types.SimpleNamespace(encoding=encoding, height=2, width=3,
                                            step=padded.shape[1], data=padded.tobytes())
                np.testing.assert_array_equal(images.ros_image_to_bgr(msg), bgr)

    def test_there_and_back(self) -> None:
        bgr = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
        msg = images.fill_ros_image(types.SimpleNamespace(), bgr)
        np.testing.assert_array_equal(images.ros_image_to_bgr(msg), bgr)

    def test_unknown_encoding_is_named(self) -> None:
        msg = types.SimpleNamespace(encoding="bayer_x", height=1, width=1, step=1, data=b"0")
        with self.assertRaisesRegex(ValueError, "bayer_x"):
            images.ros_image_to_bgr(msg)


if __name__ == "__main__":
    unittest.main()
