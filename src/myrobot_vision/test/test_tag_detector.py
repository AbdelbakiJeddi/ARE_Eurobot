"""Find tags in drawn pictures of the table and the stones. Needs OpenCV."""

import pathlib
import sys
import tempfile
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

from myrobot_vision.tag_detector import TagConfigError, TagDetector, load_tags  # noqa: E402

SHIPPED = PACKAGE / "config" / "tags.yaml"

# Camera pose from the CAD: 328.5 mm above the floor, 29 degrees down
HEIGHT, PITCH = 0.3285, np.radians(29.0)
CAMERAS = {"small": (640, 480, 530.0), "large": (2304, 1296, 933.0)}


def marker(tag_id: int, pixels: int = 240) -> np.ndarray:
    dictionary = (cv2.aruco.Dictionary_get if hasattr(cv2.aruco, "Dictionary_get")
                  else cv2.aruco.getPredefinedDictionary)(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    return draw(dictionary, tag_id, pixels)


def project(points: np.ndarray, camera: str) -> np.ndarray:
    """Points (forward, left, up) in metres, seen from below the lens on the floor, to pixels."""
    width, height, f = CAMERAS[camera]
    s, c = np.sin(PITCH), np.cos(PITCH)
    axes = np.array([[0, -1, 0], [-s, 0, -c], [c, 0, -s]])  # right, down, forward of the camera
    p = (np.asarray(points, float) - [0, 0, HEIGHT]) @ axes.T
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


def stone_wall(distance: float):
    return [(13, 0.080, (distance, 0, 0.055 + 0.110 * i), (0, -1, 0), (0, 0, 1)) for i in range(3)]


class TestTagList(unittest.TestCase):
    def _load(self, text: str):
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "tags.yaml"
            path.write_text(text, encoding="utf-8")
            return load_tags(path)

    def test_shipped_list_matches_the_2027_rules(self) -> None:
        tags = load_tags(SHIPPED)
        self.assertEqual(tags.dictionary, "DICT_4X4_50")
        self.assertEqual({i: k.name for i, k in tags.kinds.items()},
                         {13: "stone", 20: "table", 21: "table", 22: "table", 23: "table"})
        self.assertEqual(tags.kinds[13].size, 0.080)
        self.assertEqual(tags.kinds[20].size, 0.100)
        self.assertEqual({i: (x, y) for i, (x, y, _) in tags.places.items()},
                         {20: (0.6, 1.4), 21: (2.4, 1.4), 22: (0.6, 0.6), 23: (2.4, 0.6)})

    def test_mistakes_are_named(self) -> None:
        for text, message in (
            ("dictionary: DICT_4X4_50\nkinds: {a: {size: 0.1, ids: [1]}, b: {size: 0.1, ids: [1]}}", "1"),
            ("dictionary: DICT_4X4_50\nkinds: {a: {size: 0, ids: [1]}}", "size"),
            ("dictionary: DICT_4X4_50\nkinds: {}", "kinds"),
            ("dictionary: DICT_4X4_50\nkinds: {a: {size: 0.1, ids: [1]}}\nplaces: {5: [0, 0, 0]}", "5"),
        ):
            with self.subTest(text=text), self.assertRaisesRegex(TagConfigError, message):
                self._load(text)


@unittest.skipIf(cv2 is None, "OpenCV not installed")
class TestTagDetector(unittest.TestCase):
    def setUp(self) -> None:
        self.detector = TagDetector(load_tags(SHIPPED))

    def _assert_corners(self, tag, truth, limit: float) -> None:
        # corner 0 is the tag's own top left, so this also checks which way the tag is turned
        self.assertLess(np.linalg.norm(tag.corners - truth, axis=1).max(), limit)

    def test_table_tags_on_the_floor(self) -> None:
        for camera, distance in (("small", 0.45), ("large", 0.45), ("large", 1.0)):
            for tag_id in (20, 21, 22, 23):
                with self.subTest(camera=camera, distance=distance, tag_id=tag_id):
                    image, truth = picture(camera, [table_tag(distance, tag_id)])
                    found = self.detector.detect(image)
                    self.assertEqual([(t.id, t.kind, t.size) for t in found], [(tag_id, "table", 0.100)])
                    self._assert_corners(found[0], truth[0], 0.7)

    def test_three_stones_of_a_wall(self) -> None:
        image, truth = picture("large", stone_wall(0.30))
        found = self.detector.detect(image)
        self.assertEqual([(t.id, t.kind) for t in found], [(13, "stone")] * 3)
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
        frame = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        before = frame.copy()
        drawn = self.detector.draw(frame, self.detector.detect(image))
        np.testing.assert_array_equal(frame, before)
        self.assertTrue((drawn != before).any())


if __name__ == "__main__":
    unittest.main()
