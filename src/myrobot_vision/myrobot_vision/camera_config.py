"""Read cameras.yaml: which cameras exist, which one is active, how to start each one."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

FRAME_ID = "camera_optical_frame"
DRIVERS = ("v4l2", "libcamera")
# lens in cameras.yaml: (ROS distortion model, number of coefficients)
LENS_MODELS = {
    "standard": ("plumb_bob", 5),
    "wide": ("rational_polynomial", 8),
    "fisheye": ("equidistant", 4),
}
LENSES = tuple(LENS_MODELS)


class CameraConfigError(ValueError):
    """Something in cameras.yaml is wrong; the message says what."""


@dataclass(frozen=True)
class Camera:
    name: str
    driver: str
    device: str | int
    image_size: tuple[int, int]
    lens: str = "standard"
    params: dict = field(default_factory=dict)    # other settings of the ROS driver
    controls: dict = field(default_factory=dict)  # focus, exposure, ... of the camera itself


def load_camera(config_file: str | Path, name: str | None = None) -> Camera:
    """Return the named camera, or the active one when no name is given."""
    data = yaml.safe_load(Path(config_file).read_text(encoding="utf-8")) or {}
    cameras = data.get("cameras") or {}
    name = name or data.get("active")
    if name not in cameras:
        raise CameraConfigError(
            f"Unknown camera '{name}'. Cameras in {config_file}: {', '.join(sorted(cameras))}")

    entry = cameras[name] or {}

    def fail(message: str) -> CameraConfigError:
        return CameraConfigError(f"Camera '{name}': {message}")

    unknown = set(entry) - {"driver", "device", "image_size", "lens", "params", "controls"}
    if unknown:
        raise fail(f"unknown setting {', '.join(sorted(unknown))}")
    if entry.get("driver") not in DRIVERS:
        raise fail(f"driver must be one of {', '.join(DRIVERS)}")
    if entry.get("lens", "standard") not in LENSES:
        raise fail(f"lens must be one of {', '.join(LENSES)}")
    if entry.get("device") is None:
        raise fail("device is missing")
    size = entry.get("image_size")
    if not (isinstance(size, list) and len(size) == 2
            and all(isinstance(v, int) and v > 0 for v in size)):
        raise fail("image_size must be [width, height]")

    return Camera(
        name=str(name),
        driver=entry["driver"],
        device=entry["device"],
        image_size=(size[0], size[1]),
        lens=entry.get("lens", "standard"),
        params=dict(entry.get("params") or {}),
        controls=dict(entry.get("controls") or {}),
    )


def calibration_path(config_file: str | Path, camera: Camera) -> Path:
    """One file per camera and picture size: a calibration is only right for that size."""
    width, height = camera.image_size
    return Path(config_file).parent / "calibration" / f"{camera.name}_{width}x{height}.yaml"


def driver_node(camera: Camera, camera_info_url: str) -> dict:
    """ROS node to start. Every driver ends up on /camera/image_raw and /camera/camera_info."""
    width, height = camera.image_size
    if camera.driver == "v4l2":
        node = {"package": "v4l2_camera", "executable": "v4l2_camera_node",
                "name": "v4l2_camera", "namespace": "camera"}
        parameters = {"video_device": str(camera.device), "image_size": [width, height],
                      "camera_frame_id": FRAME_ID}
    else:
        node = {"package": "camera_ros", "executable": "camera_node",
                "name": "camera", "namespace": ""}
        parameters = {"camera": camera.device, "width": width, "height": height,
                      "frame_id": FRAME_ID}
    node["parameters"] = {
        **parameters, "camera_info_url": camera_info_url, **camera.params, **camera.controls}
    return node
