"""Find tags and measure stones in drawn pictures of the table. Needs OpenCV."""

from __future__ import annotations

import pathlib
import sys
import types
import unittest

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None
else:
    cv2.setNumThreads(1)

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from myrobot_vision import images  # noqa: E402
if cv2 is not None:
    from myrobot_vision.tags import (  # noqa: E402
        Lens, Tag, TagDetector, Wall, describe, draw, measure_wall)

# Camera pose from the CAD: 117 mm ahead of the wheels, 328.5 mm above the floor, 29 degrees down
AHEAD, HEIGHT, PITCH = 0.117, 0.3285, np.radians(29.0)
CAMERAS = {"small": (640, 480, 530.0), "large": (2304, 1296, 933.0)}


def marker(tag_id: int, pixels: int = 240) -> np.ndarray:
    dictionary = (cv2.aruco.Dictionary_get if hasattr(cv2.aruco, "Dictionary_get")
                  else cv2.aruco.getPredefinedDictionary)(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    return draw(dictionary, tag_id, pixels)


def camera_axes() -> np.ndarray:
    """Columns: right, down and forward of the camera, in robot axes."""
    s, c = np.sin(PITCH), np.cos(PITCH)
    return np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]])


def lens(camera: str) -> Lens:
    width, height, f = CAMERAS[camera]
    k = np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])
    return Lens(k, np.zeros(5), "plumb_bob", camera_axes(), np.array([AHEAD, 0, HEIGHT]))


def project(points: np.ndarray, camera: str) -> np.ndarray:
    """Points (forward, left, up) in metres, seen from below the lens on the floor, to pixels."""
    width, height, f = CAMERAS[camera]
    p = (np.asarray(points, float) - [0, 0, HEIGHT]) @ camera_axes()
    return np.c_[f * p[:, 0] / p[:, 2] + width / 2, f * p[:, 1] / p[:, 2] + height / 2]


def picture(camera: str, tags: list, noise: float = 4.0, light: float = 1.0):
    """Draw tags given as (id, size, centre, right, up); returns the picture and true corners."""
    width, height, _ = CAMERAS[camera]
    fine = 3 if width < 1000 else 2  # draw larger, then shrink, for soft edges like a real camera
    big = np.full((height * fine, width * fine), 120, np.uint8)
    truth = []
    for tag_id, size, centre, right, up in tags:
        centre, right, up = (np.asarray(v, float) for v in (centre, right, up))

        def corners(side):
            return np.array([centre + side / 2 * (a * right + b * up)
                             for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))])

        art = cv2.copyMakeBorder(marker(tag_id), 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255)
        outer = project(corners(size * 1.25), camera)
        n = art.shape[0]
        source = np.float32([[0, 0], [n, 0], [n, n], [0, n]]) - 0.5
        h = cv2.getPerspectiveTransform(source, np.float32((outer + 0.5) * fine - 0.5))
        layer = cv2.warpPerspective(art, h, big.shape[::-1])
        mask = cv2.warpPerspective(np.full_like(art, 255), h, big.shape[::-1])
        big = np.where(mask > 127, layer, big)
        truth.append(project(corners(size), camera))
    small = cv2.resize(big, (width, height), interpolation=cv2.INTER_AREA).astype(float) * light
    small += np.random.default_rng(1).normal(0, noise, small.shape)
    return np.clip(small, 0, 255).astype(np.uint8), truth


def table_tag(distance: float, tag_id: int = 20, left: float = 0.0):
    return (tag_id, 0.100, (distance, left, 0), (0, -1, 0), (1, 0, 0))


def stone(x: float, y: float = 0.0, yaw: float = 0.0, row: int = 0, turn: float = 0.0):
    """Front tag of a lying stone; x and y from the wheels. turn: the tag turned in its own plane."""
    right, up = np.array([np.sin(yaw), -np.cos(yaw), 0]), np.array([0, 0, 1.0])
    c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
    return (13, 0.080, (x - AHEAD, y, 0.055 + 0.110 * row), c * right + s * up, c * up - s * right)


def stone_wall(x: float, y: float = 0.0, yaw: float = 0.0, turns=(0, 0, 0)) -> list:
    return [stone(x, y, yaw, row, turn) for row, turn in enumerate(turns)]


@unittest.skipIf(cv2 is None, "OpenCV not installed")
class TestTagDetector(unittest.TestCase):
    def setUp(self) -> None:
        self.detector = TagDetector()

    def _assert_corners(self, tag, truth, limit: float) -> None:
        # corner 0 is the tag's own top left, so this also checks which way the tag is turned
        self.assertLess(np.linalg.norm(tag.corners - truth, axis=1).max(), limit)

    def test_table_tags_on_the_floor(self) -> None:
        for camera, distance in (("small", 0.45), ("large", 0.45), ("large", 1.0)):
            for tag_id in (20, 21, 22, 23):
                with self.subTest(camera=camera, distance=distance, tag_id=tag_id):
                    image, truth = picture(camera, [table_tag(distance, tag_id)])
                    found = self.detector.detect(image)
                    self.assertEqual([t.id for t in found], [tag_id])
                    self._assert_corners(found[0], truth[0], 0.7)

    def test_three_stones_of_a_wall(self) -> None:
        image, truth = picture("large", stone_wall(0.417))
        found = self.detector.detect(image)
        self.assertEqual([t.id for t in found], [13] * 3)
        found.sort(key=lambda t: -t.corners[:, 1].mean())  # lowest stone first
        for tag, corners in zip(found, truth):
            self._assert_corners(tag, corners, 0.7)

    def test_tag_turned_upside_down(self) -> None:
        image, truth = picture("large", [(13, 0.080, (0.3, 0, 0.165), (0, 1, 0), (0, 0, -1))])
        found = self.detector.detect(image)
        self.assertEqual(len(found), 1)
        self._assert_corners(found[0], truth[0], 0.7)

    def test_other_numbers_are_ignored(self) -> None:
        image, _ = picture("large", [table_tag(0.6, 7, 0.2), table_tag(0.6, 47, -0.2), table_tag(0.6, 22)])
        self.assertEqual([t.id for t in self.detector.detect(image)], [22])

    def test_dark_and_noisy_picture(self) -> None:
        image, _ = picture("large", [table_tag(0.7)], noise=8.0, light=0.35)
        self.assertEqual([t.id for t in self.detector.detect(image)], [20])

    def test_no_tag_in_a_messy_picture(self) -> None:
        rng = np.random.default_rng(0)
        for _ in range(10):
            image = np.full((480, 640), 128, np.uint8)
            for _ in range(150):
                x, y, w, h = (int(v) for v in rng.integers(0, (600, 440, 90, 90)))
                cv2.rectangle(image, (x, y), (x + w, y + h), int(rng.integers(0, 256)), -1)
            self.assertEqual(self.detector.detect(image), [])

    def test_drawing_leaves_the_original_alone(self) -> None:
        image, _ = picture("small", [table_tag(0.45)])
        before = image.copy()
        drawn = draw(image, self.detector.detect(image), "no stone")
        np.testing.assert_array_equal(image, before)
        self.assertTrue((drawn != before[..., None]).any())


@unittest.skipIf(cv2 is None, "OpenCV not installed")
class TestMeasureWall(unittest.TestCase):
    """The wall is measured where the picture is taken: near face about 335 mm from the wheels."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.detector = TagDetector()

    def _measure(self, tags: list, camera: str = "large") -> Wall:
        return measure_wall(self.detector.detect(picture(camera, tags)[0]), lens(camera))

    def _assert_place(self, wall: Wall, x: float, y: float, yaw: float, mm=2.0, deg=0.5) -> None:
        self.assertLess(abs(wall.x - x) * 1000, mm)
        self.assertLess(abs(wall.y - y) * 1000, mm)
        self.assertLess(np.degrees(abs(wall.yaw - yaw)), deg)

    def test_whole_wall(self) -> None:
        for x, y, degrees in ((0.335, 0, 0), (0.33, 0.03, 10), (0.36, -0.03, -10), (0.40, 0.05, 20)):
            with self.subTest(x=x, y=y, degrees=degrees):
                wall = self._measure(stone_wall(x, y, np.radians(degrees)))
                self.assertEqual((wall.stones, wall.standing), (3, False))
                self._assert_place(wall, x, y, np.radians(degrees))

    def test_usb_camera_does_not_see_the_top_stone(self) -> None:
        # Normal lens, 29 degrees down: two tags fit in the picture. The place is still right
        wall = self._measure(stone_wall(0.45, 0.02, 0.1), "small")
        self.assertEqual(wall.stones, 2)
        self._assert_place(wall, 0.45, 0.02, 0.1)

    def test_stones_lying_upside_down(self) -> None:
        wall = self._measure(stone_wall(0.335, 0.01, 0.05, turns=(180, 0, 180)))
        self.assertEqual(wall.stones, 3)
        self._assert_place(wall, 0.335, 0.01, 0.05)

    def test_top_stones_already_taken(self) -> None:
        wall = self._measure(stone_wall(0.335, 0.01, 0.05)[:2])
        self.assertEqual(wall.stones, 2)
        self._assert_place(wall, 0.335, 0.01, 0.05)

    def test_tag_on_top_of_a_stone_is_not_a_second_stone(self) -> None:
        top = (13, 0.080, (0.335 + 0.055 - AHEAD, 0, 0.110), (0, -1, 0), (1, 0, 0))
        wall = self._measure([stone(0.335), top])
        self.assertEqual(wall.stones, 1)
        self._assert_place(wall, 0.335, 0, 0)

    def test_standing_stone(self) -> None:
        for turn in (90, -90):
            _, size, (x, y, _), right, up = stone(0.36, 0.02, 0.1, turn=turn)
            wall = self._measure([(13, size, (x, y, 0.160), right, up)])
            with self.subTest(turn=turn):
                self.assertEqual((wall.stones, wall.standing), (0, True))
                self._assert_place(wall, 0.36, 0.02, 0.1, deg=1.0)

    def test_neighbour_standing_stone_does_not_merge(self) -> None:
        near = stone(0.36, 0.0, 0.0, turn=90)
        side = stone(0.365, 0.11, 0.0, turn=90)
        wall = self._measure([(13, near[1], (near[2][0], near[2][1], 0.160), near[3], near[4]),
                              (13, side[1], (side[2][0], side[2][1], 0.160), side[3], side[4])])
        self.assertEqual((wall.stones, wall.standing), (0, True))
        self._assert_place(wall, 0.36, 0.0, 0.0, deg=1.0)

    def test_impossible_fit_is_rejected(self) -> None:
        # Stretching corners horizontally forces cos^2 + sin^2 far from 1 (or a bogus tilt).
        tag_id, size, centre, right, up = stone(0.34, 0.0, 0.0)
        corners = np.array([np.array(centre) + size / 2 * (a * right + b * up)
                            for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))])
        k, d = np.array([[933.0, 0, 640.0], [0, 933.0, 480.0], [0, 0, 1]]), np.zeros(5)
        seen = ((corners - [0, 0, HEIGHT]) @ camera_axes()).reshape(1, -1, 3)
        pixels, _ = cv2.projectPoints(seen, np.zeros(3), np.zeros(3), k, d)
        pixels = pixels.reshape(4, 2)
        centre_px = pixels.mean(axis=0)
        stretched = centre_px + (pixels - centre_px) * np.array([3.0, 1.0])
        wall = measure_wall([Tag(tag_id, stretched)], Lens(k, d, "plumb_bob", camera_axes(), np.array([AHEAD, 0, HEIGHT])))
        self.assertEqual(wall, Wall())

    def test_neighbour_wall_does_not_disturb(self) -> None:
        wall = self._measure(stone_wall(0.40) + stone_wall(0.42, 0.33))
        self.assertEqual(wall.stones, 3)
        self._assert_place(wall, 0.40, 0, 0)

    def test_nothing_to_measure(self) -> None:
        self.assertEqual(self._measure([]), Wall())
        self.assertEqual(self._measure([table_tag(0.45)]), Wall())
        self.assertEqual(describe(Wall()), "no stone")

    def test_every_lens_type(self) -> None:
        """Exact corners through a bent lens must give the exact place."""
        for model, f, d in (("plumb_bob", 530.0, [0.10, -0.22, 0.001, -0.002, 0.0]),
                            ("rational_polynomial", 933.0,
                             [0.30, 0.05, 0.0003, -0.0002, 0.002, 0.62, 0.11, 0.006]),
                            ("equidistant", 420.0, [0.03, -0.01, 0.004, -0.001])):
            with self.subTest(model=model):
                self._assert_exact(0.34, -0.02, 0.12, model, f, d)

    def test_exactly_straight_ahead(self) -> None:
        # OpenCV gives NaN for some of these
        for x in np.arange(0.300, 0.500, 0.005):
            with self.subTest(x=x):
                self._assert_exact(x, 0.0, 0.0, "plumb_bob", 933.0, [0.0] * 5)

    def _assert_exact(self, x, y, yaw, model, f, d) -> None:
        k, d = np.array([[f, 0, 640.0], [0, f, 480.0], [0, 0, 1]]), np.array(d)
        bend = cv2.fisheye.projectPoints if model == "equidistant" else cv2.projectPoints
        tags = []
        for tag_id, size, centre, right, up in stone_wall(x, y, yaw):
            corners = np.array([np.array(centre) + size / 2 * (a * right + b * up)
                                for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))])
            seen = ((corners - [0, 0, HEIGHT]) @ camera_axes()).reshape(1, -1, 3)
            pixels, _ = bend(seen, np.zeros(3), np.zeros(3), k, d)
            tags.append(Tag(tag_id, pixels.reshape(4, 2)))
        wall = measure_wall(tags, Lens(k, d, model, camera_axes(), np.array([AHEAD, 0, HEIGHT])))
        self.assertEqual(wall.stones, 3)
        self._assert_place(wall, x, y, yaw, mm=0.1, deg=0.05)


class TestRosImages(unittest.TestCase):
    def test_encodings(self) -> None:
        bgr = np.random.default_rng(0).integers(0, 256, (4, 6, 3), np.uint8)
        alpha = np.full((4, 6, 1), 9, np.uint8)
        for encoding, pixels in (("bgr8", bgr), ("rgb8", bgr[..., ::-1]),
                                 ("bgra8", np.dstack([bgr, alpha])),
                                 ("rgba8", np.dstack([bgr[..., ::-1], alpha])),
                                 ("mono8", bgr[..., 1:2])):
            rows = pixels.reshape(4, -1)
            padded = np.hstack([rows, np.zeros((4, 5), np.uint8)])  # some drivers fill up each line
            msg = types.SimpleNamespace(height=4, width=6, step=padded.shape[1],
                                        encoding=encoding, data=padded.tobytes())
            with self.subTest(encoding=encoding):
                np.testing.assert_array_equal(images.ros_image_to_gray(msg), bgr[..., 1])
                expected_bgr = np.repeat(bgr[..., 1:2], 3, axis=2) if encoding == "mono8" else bgr
                np.testing.assert_array_equal(images.ros_image_to_bgr(msg), expected_bgr)

    def test_there_and_back(self) -> None:
        bgr = np.random.default_rng(1).integers(0, 256, (5, 3, 3), np.uint8)
        msg = images.fill_ros_image(types.SimpleNamespace(), bgr)
        np.testing.assert_array_equal(images.ros_image_to_gray(msg), bgr[..., 1])
        np.testing.assert_array_equal(images.ros_image_to_bgr(msg), bgr)

    def test_bad_image_size_is_explained(self) -> None:
        msg = types.SimpleNamespace(height=4, width=6, step=10, encoding="bgr8", data=b"\x00" * 40)
        with self.assertRaisesRegex(ValueError, "size mismatch"):
            images.ros_image_to_gray(msg)
        msg = types.SimpleNamespace(height=4, width=6, step=18, encoding="bgr8", data=b"\x00" * 20)
        with self.assertRaisesRegex(ValueError, "size mismatch"):
            images.ros_image_to_bgr(msg)

    def test_unknown_encoding_says_what_to_do(self) -> None:
        msg = types.SimpleNamespace(encoding="nv12")
        with self.assertRaisesRegex(ValueError, "cameras.yaml"):
            images.ros_image_to_gray(msg)


if __name__ == "__main__":
    unittest.main()
