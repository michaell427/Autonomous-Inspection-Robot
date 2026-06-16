"""QR bay ID from camera image (OpenCV QRCodeDetector)."""

from __future__ import annotations

import re

import cv2
import numpy as np


_QR = cv2.QRCodeDetector()
_PATTERN = re.compile(r"^BAY-(\d+)$")


def decode_bay_id(bgr: np.ndarray) -> int | None:
    if bgr is None or bgr.size == 0:
        return None
    data, _, _ = _QR.detectAndDecode(bgr)
    if not data:
        return None
    match = _PATTERN.match(data.strip())
    if not match:
        return None
    return int(match.group(1))
