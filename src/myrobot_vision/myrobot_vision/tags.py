"""Find the ArUco tags of Eurobot 2027 in a picture and measure the stones in front of the robot."""

from __future__ import annotations

from typing import NamedTuple

import cv2
import numpy as np

# Numbers and black square sizes [m] from the 2027 rules, version 1.0
DICTIONARY = cv2.aruco.DICT_4X4_50
STONE = 13                         # on the four long faces of every stone
STONE_TAG = 0.080
STONE_LENGTH, STONE_HEIGHT = 0.320, 0.110
KNOWN = {STONE: "stone", 20: "table", 21: "table", 22: "table", 23: "table"}
HALF = STONE_TAG / 2
SQUARE = np.array([[-HALF, HALF, 0], [HALF, HALF, 0], [HALF, -HALF, 0], [-HALF, -HALF, 0]])
SAME_WALL = 0.12                   # tags of one wall are above each other, closer than this [m]


class Tag(NamedTuple):
    id: int
    corners: np.ndarray  # 4 x 2 pixels: the tag's own top left, top right, bottom right, bottom left


class Lens(NamedTuple):
    """How the camera bends light (camera_info) and where it sits on the robot."""
    k: np.ndarray         # 3 x 3
    d: np.ndarray
    model: str            # ROS distortion model
    rotation: np.ndarray  # 3 x 3, camera_optical_frame to robot
    position: np.ndarray  # [m], from the floor point between the wheels


class Wall(NamedTuple):
    stones: int = 0          # lying stones seen on top of each other
    standing: bool = False   # one stone standing on its end
    x: float = 0.0           # middle of the near face [m], x forward, y left
    y: float = 0.0
    yaw: float = 0.0         # turn needed to face it squarely [rad]


class TagDetector:
    """Works with OpenCV 4.6 (Ubuntu 24.04) and with the newer ArUco interface."""

    def __init__(self) -> None:
        aruco = cv2.aruco
        new = hasattr(aruco, "ArucoDetector")
        parameters = aruco.DetectorParameters() if new else aruco.DetectorParameters_create()
        # OpenCV 4.6 merges outlines that are close together and keeps the larger one. With the
        # normal 0.05 that is the edge of the white border, and near tags are not found at all.
        parameters.minMarkerDistanceRate = 0.02
        if new:
            self._find = aruco.ArucoDetector(
                aruco.getPredefinedDictionary(DICTIONARY), parameters).detectMarkers
        else:
            dictionary = aruco.Dictionary_get(DICTIONARY)
            self._find = lambda gray: aruco.detectMarkers(gray, dictionary, parameters=parameters)

    def detect(self, gray: np.ndarray) -> list[Tag]:
        # The light blur removes camera noise: more tags found, and several times faster
        found, ids, _ = self._find(cv2.GaussianBlur(gray, (3, 3), 0))
        if ids is None:
            return []
        return [Tag(int(i), _refine(gray, c)) for c, i in zip(found, ids.ravel()) if int(i) in KNOWN]


def _refine(gray: np.ndarray, corners: np.ndarray) -> np.ndarray:
    """Move the corners to a fraction of a pixel.

    The search window stays smaller than one square of the tag. OpenCV's fixed window reaches
    the next square on small or slanted tags and pulls the corner away.
    """
    points = corners.reshape(4, 2)
    shortest = np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1).min()
    window = int(np.clip(shortest / 6 / 2, 1, 5))  # a 4x4 tag is 6 squares wide
    refined = cv2.cornerSubPix(
        gray, points.reshape(-1, 1, 2).astype(np.float32).copy(), (window, window), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    return refined.reshape(4, 2)


def _straight(corners: np.ndarray, lens: Lens) -> np.ndarray:
    """Pixels to directions (right, down) per metre ahead, without the bending of the lens."""
    points = corners.reshape(-1, 1, 2).astype(np.float64)
    undistort = cv2.fisheye.undistortPoints if lens.model == "equidistant" else cv2.undistortPoints
    return undistort(points, lens.k, lens.d).reshape(-1, 2)


def _tag_pose(rays: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    """Rotation and position of one stone tag, seen from the camera."""
    # The first method is made for squares, but gives NaN when the tag is exactly straight ahead
    for method in (cv2.SOLVEPNP_IPPE_SQUARE, cv2.SOLVEPNP_ITERATIVE):
        ok, rvec, tvec = cv2.solvePnP(SQUARE, rays, np.eye(3), None, flags=method)
        if ok and np.isfinite(rvec).all() and np.isfinite(tvec).all():
            return cv2.Rodrigues(rvec)[0], tvec.ravel()
    return None


def measure_wall(tags: list[Tag], lens: Lens) -> Wall:
    """Position of the nearest stones, from all their tags together."""
    seen = []  # distance, middle, corners around the middle, directions, standing
    for tag in tags:
        if tag.id != STONE:
            continue
        rays = _straight(tag.corners, lens)
        pose = _tag_pose(rays)
        if pose is None:
            continue
        turn = lens.rotation @ pose[0]
        if abs(turn[2, 2]) > 0.5:
            continue  # the tag on top of a stone: it says nothing about the front
        middle = lens.rotation @ pose[1] + lens.position
        seen.append((np.hypot(*middle[:2]), middle, SQUARE @ turn.T, rays, bool(abs(turn[2, 1]) < 0.7)))
    if not seen:
        return Wall()

    closest = min(seen, key=lambda s: s[0])
    _, nearest, _, _, standing = closest
    if standing:
        # Standing stones can sit side by side closer than SAME_WALL (and two faces of one stone
        # can both be visible), so measure only the nearest face.
        group = [closest]
    else:
        group = [s for s in seen if not s[4] and np.hypot(*(s[1] - nearest)[:2]) <= SAME_WALL]

    rows, left, right = set(), [], []
    for _, middle, around, rays, _ in group:
        row = 0 if standing else round(middle[2] / STONE_HEIGHT - 0.5)
        if not 0 <= row <= 2:
            continue
        rows.add(row)
        height = STONE_LENGTH / 2 if standing else (row + 0.5) * STONE_HEIGHT
        # Stones may be upside down, so sort the corners by where they really are.
        # Corner on the robot: (x - a sin(yaw), y + a cos(yaw), z). Each picture direction gives
        # two equations that are linear in x, y, cos(yaw), sin(yaw): no guess, no repeating.
        for (_, dy, dz), ray in zip(around, rays):
            a, z = np.copysign(HALF, dy), height + np.copysign(HALF, dz)
            for i in (0, 1):
                w = lens.rotation[:, i] - ray[i] * lens.rotation[:, 2]
                left.append([w[0], w[1], a * w[1], -a * w[0]])
                right.append(w @ lens.position - w[2] * z)
    if not rows:
        return Wall()
    x, y, c, s = np.linalg.lstsq(np.array(left), np.array(right), rcond=None)[0]
    if not (np.isfinite((x, y, c, s)).all() and x > 0.0 and 0.7 <= np.hypot(c, s) <= 1.3):
        return Wall()
    return Wall(0 if standing else len(rows), standing, float(x), float(y), float(np.arctan2(s, c)))


def describe(wall: Wall) -> str:
    if not wall.stones and not wall.standing:
        return "no stone"
    what = "standing stone" if wall.standing else f"{wall.stones} lying"
    return f"{what}: x {wall.x * 1000:.0f} mm, y {wall.y * 1000:.0f} mm, {np.degrees(wall.yaw):.1f} deg"


def draw(gray: np.ndarray, tags: list[Tag], text: str = "") -> np.ndarray:
    """BGR copy of the picture with outline, number and kind of each tag."""
    out = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    thick = max(2, gray.shape[1] // 600)

    def write(words: str, x: int, y: int) -> None:
        cv2.putText(out, words, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.35 * thick, (0, 255, 0), thick)

    for tag in tags:
        points = np.round(tag.corners).astype(np.int32)
        cv2.polylines(out, [points.reshape(-1, 1, 2)], True, (0, 255, 0), thick)
        cv2.circle(out, tuple(int(v) for v in points[0]), 2 * thick, (0, 0, 255), -1)
        write(f"{tag.id} {KNOWN[tag.id]}", int(points[:, 0].min()), int(points[:, 1].min()) - 8)
    write(text, 10, 15 * thick)
    return out
