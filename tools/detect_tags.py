#!/usr/bin/env python3
"""Show which ArUco tags the camera sees. No calibration needed.

  python3 tools/detect_tags.py                      # active camera, prints what it sees
  python3 tools/detect_tags.py --save tags.png      # also saves the newest picture with the tags drawn
  python3 tools/detect_tags.py --images photo.jpg   # pictures instead of the camera
"""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import sys

TOOLS_DIR = str(Path(__file__).resolve().parent)
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from calibrate_camera import DEFAULT_CONFIG, DeviceSource, RosSource, _import_cv2  # noqa: E402

from myrobot_vision.camera_config import CameraConfigError, load_camera  # noqa: E402


def list_tags(tags, known: dict[int, str]) -> str:
    counts = Counter(t.id for t in tags)
    return ", ".join(
        f"{tag_id} {known[tag_id]}" + (f" x{n}" if n > 1 else "") for tag_id, n in sorted(counts.items())
    ) or "no tag"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Show which ArUco tags the camera sees.")
    parser.add_argument("--camera", default=None, help="Name from cameras.yaml (default: active).")
    parser.add_argument("--ros", action="store_true", help="Pictures from the running ROS driver.")
    parser.add_argument("--images", nargs="+", default=None, help="Picture files to look at instead.")
    parser.add_argument("--save", default=None, help="Save the picture with the tags drawn here.")
    args = parser.parse_args(argv)
    if args.save and args.images and len(args.images) > 1:
        parser.error("--save works with one picture")

    cv2 = _import_cv2()
    from myrobot_vision.tags import KNOWN, TagDetector, draw

    detector = TagDetector()

    def look(frame) -> str:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        tags = detector.detect(gray)
        if args.save and not cv2.imwrite(args.save, draw(gray, tags)):
            raise SystemExit(f"Cannot write {args.save}")
        return list_tags(tags, KNOWN)

    if args.images:
        for name in args.images:
            frame = cv2.imread(name)
            print(f"{Path(name).name}: {'not a readable picture' if frame is None else look(frame)}")
        return 0

    try:
        camera = load_camera(DEFAULT_CONFIG, args.camera)
    except CameraConfigError as exc:
        parser.error(str(exc))
    source = RosSource(camera) if args.ros or camera.driver != "v4l2" else DeviceSource(cv2, camera)
    print(f"Camera '{camera.name}'. Ctrl+C stops.")
    last = None
    try:
        while True:
            frame = source.read()
            if frame is None:
                continue
            text = look(frame)
            if text != last:
                print(text, flush=True)
                last = text
    except KeyboardInterrupt:
        return 0
    finally:
        source.close()


if __name__ == "__main__":
    sys.exit(main())
