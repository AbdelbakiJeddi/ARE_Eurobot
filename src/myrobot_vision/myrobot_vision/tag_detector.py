"""Find ArUco tags in a picture and say what each one is."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


class TagConfigError(ValueError):
    """Something in tags.yaml is wrong; the message says what."""


@dataclass(frozen=True)
class TagKind:
    name: str    # "table", "stone"
    size: float  # side of the black square [m]


@dataclass(frozen=True)
class TagList:
    dictionary: str
    kinds: dict[int, TagKind]                          # by tag number
    places: dict[int, tuple[float, float, float]]      # x [m], y [m], direction [degrees]


@dataclass(frozen=True)
class Tag:
    id: int
    kind: str
    size: float
    corners: np.ndarray  # 4 x 2 pixels: the tag's own top left, top right, bottom right, bottom left


def load_tags(path: str | Path) -> TagList:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    kinds: dict[int, TagKind] = {}
    for name, entry in (data.get("kinds") or {}).items():
        size = entry.get("size")
        if not isinstance(size, (int, float)) or size <= 0:
            raise TagConfigError(f"kinds.{name}: size must be a number above 0")
        for tag_id in entry.get("ids") or []:
            if tag_id in kinds:
                raise TagConfigError(f"Tag {tag_id} is listed as {kinds[tag_id].name} and {name}")
            kinds[int(tag_id)] = TagKind(str(name), float(size))
    if not kinds:
        raise TagConfigError("kinds is empty: no tag would ever be found")

    places = {}
    for tag_id, place in (data.get("places") or {}).items():
        if tag_id not in kinds:
            raise TagConfigError(f"places: tag {tag_id} is not in kinds")
        if not isinstance(place, list) or len(place) != 3:
            raise TagConfigError(f"places: tag {tag_id} needs [x, y, direction]")
        places[int(tag_id)] = tuple(float(v) for v in place)
    return TagList(str(data.get("dictionary")), kinds, places)


class TagDetector:
    """Works with OpenCV 4.6 (Ubuntu 24.04) and with the newer ArUco interface."""

    def __init__(self, tags: TagList) -> None:
        import cv2
        self.cv2 = cv2
        self.tags = tags
        aruco = cv2.aruco
        code = getattr(aruco, tags.dictionary, None)
        if code is None:
            raise TagConfigError(f"Unknown dictionary '{tags.dictionary}'")
        new = hasattr(aruco, "ArucoDetector")
        parameters = aruco.DetectorParameters() if new else aruco.DetectorParameters_create()
        # OpenCV 4.6 merges outlines that are close together and keeps the larger one. With the
        # normal 0.05 that is the edge of the white border, and near tags are not found at all.
        parameters.minMarkerDistanceRate = 0.02
        if new:
            self._find = aruco.ArucoDetector(
                aruco.getPredefinedDictionary(code), parameters).detectMarkers
        else:
            dictionary = aruco.Dictionary_get(code)
            self._find = lambda gray: aruco.detectMarkers(gray, dictionary, parameters=parameters)

    def detect(self, gray: np.ndarray) -> list[Tag]:
        # The light blur removes camera noise: more tags found, and several times faster
        found, ids, _ = self._find(self.cv2.GaussianBlur(gray, (3, 3), 0))
        if ids is None:
            return []
        out = []
        for corners, tag_id in zip(found, ids.ravel()):
            kind = self.tags.kinds.get(int(tag_id))
            if kind is not None:
                out.append(Tag(int(tag_id), kind.name, kind.size, self._refine(gray, corners)))
        return out

    def _refine(self, gray: np.ndarray, corners: np.ndarray) -> np.ndarray:
        """Move the corners to a fraction of a pixel.

        The search window stays smaller than one square of the tag. OpenCV's fixed window reaches
        the next square on small or slanted tags and pulls the corner away.
        """
        cv2 = self.cv2
        points = corners.reshape(4, 2)
        shortest = np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1).min()
        window = int(np.clip(shortest / 6 / 2, 1, 5))  # a 4x4 tag is 6 squares wide
        refined = cv2.cornerSubPix(
            gray, points.reshape(-1, 1, 2).astype(np.float32).copy(), (window, window), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
        return refined.reshape(4, 2)

    def draw(self, frame: np.ndarray, tags: list[Tag]) -> np.ndarray:
        """Copy of the BGR picture with outline, number and kind of each tag."""
        cv2 = self.cv2
        out = frame.copy()
        thick = max(2, frame.shape[1] // 600)
        for tag in tags:
            points = np.round(tag.corners).astype(np.int32)
            cv2.polylines(out, [points.reshape(-1, 1, 2)], True, (0, 255, 0), thick)
            cv2.circle(out, tuple(int(v) for v in points[0]), 2 * thick, (0, 0, 255), -1)
            cv2.putText(out, f"{tag.id} {tag.kind}", (int(points[:, 0].min()), int(points[:, 1].min()) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35 * thick, (0, 255, 0), thick)
        return out
