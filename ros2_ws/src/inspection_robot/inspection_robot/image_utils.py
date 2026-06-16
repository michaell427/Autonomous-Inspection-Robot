"""Convert sensor_msgs/Image to OpenCV without cv_bridge."""

from __future__ import annotations

import numpy as np
from sensor_msgs.msg import Image


def image_to_bgr(msg: Image) -> np.ndarray | None:
    if msg.height <= 0 or msg.width <= 0 or not msg.data:
        return None
    channels = 3
    if msg.encoding in ("bgr8", "rgb8"):
        channels = 3
    elif msg.encoding in ("mono8", "8UC1"):
        channels = 1
    else:
        return None

    arr = np.frombuffer(msg.data, dtype=np.uint8)
    expected = msg.height * msg.step
    if arr.size < expected:
        return None
    if channels == 1:
        gray = arr.reshape(msg.height, msg.step)[:, : msg.width]
        import cv2

        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    row = msg.step // channels
    bgr = arr.reshape(msg.height, row, channels)[:, : msg.width, :]
    if msg.encoding == "rgb8":
        import cv2

        return cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
    return np.ascontiguousarray(bgr)
