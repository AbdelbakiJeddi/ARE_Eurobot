"""Convert between sensor_msgs/Image and OpenCV pictures without cv_bridge."""

import numpy as np

# encoding: (channels, where blue, green and red are)
_ENCODINGS = {
    "bgr8": (3, [0, 1, 2]),
    "rgb8": (3, [2, 1, 0]),
    "bgra8": (4, [0, 1, 2]),
    "rgba8": (4, [2, 1, 0]),
    "mono8": (1, [0, 0, 0]),
}


def ros_image_to_bgr(msg) -> np.ndarray:
    if msg.encoding not in _ENCODINGS:
        raise ValueError(
            f"Picture encoding '{msg.encoding}' is not supported. "
            "Set the driver to rgb8 or bgr8 in cameras.yaml.")
    channels, order = _ENCODINGS[msg.encoding]
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    return np.ascontiguousarray(pixels[..., order])


def fill_ros_image(msg, bgr: np.ndarray):
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = bgr.tobytes()
    return msg
