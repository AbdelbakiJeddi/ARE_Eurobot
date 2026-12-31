"""Convert between sensor_msgs/Image and OpenCV pictures without cv_bridge."""

import numpy as np

_CHANNELS = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}


def _rows(msg) -> tuple[np.ndarray, int]:
    channels = _CHANNELS.get(msg.encoding)
    if channels is None:
        raise ValueError(
            f"Picture encoding '{msg.encoding}' is not supported. "
            "Set the driver to rgb8 or bgr8 in cameras.yaml.")
    row_bytes = msg.width * channels
    expected = msg.height * msg.step
    if msg.step < row_bytes or len(msg.data) != expected:
        raise ValueError(
            f"Picture size mismatch for {msg.width}x{msg.height} {msg.encoding}: "
            f"step={msg.step} (need >= {row_bytes}), data={len(msg.data)} bytes (expected {expected}).")
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step), channels


def ros_image_to_gray(msg) -> np.ndarray:
    """The green channel: as good as grey for black and white tags, and nothing to compute."""
    rows, channels = _rows(msg)
    green = 0 if channels == 1 else 1
    return np.ascontiguousarray(rows[:, green: msg.width * channels: channels])


def ros_image_to_bgr(msg) -> np.ndarray:
    """Convert a ROS Image message to a contiguous BGR OpenCV array."""
    rows, channels = _rows(msg)
    pixels = rows[:, : msg.width * channels]
    if msg.encoding == "mono8":
        return np.repeat(pixels[..., None], 3, axis=2)
    image = pixels.reshape(msg.height, msg.width, channels)
    if msg.encoding == "bgr8":
        return np.ascontiguousarray(image)
    if msg.encoding == "rgb8":
        return np.ascontiguousarray(image[..., ::-1])
    if msg.encoding == "bgra8":
        return np.ascontiguousarray(image[..., :3])
    return np.ascontiguousarray(image[..., [2, 1, 0]])  # rgba8


def fill_ros_image(msg, bgr: np.ndarray):
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = bgr.tobytes()
    return msg
