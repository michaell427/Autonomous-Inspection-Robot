"""Gauge needle angle from camera image (OpenCV)."""

from __future__ import annotations

import math

import cv2
import numpy as np


def detect_needle_angle_rad(bgr: np.ndarray) -> float | None:
    """Estimate needle angle (rad) from a panel camera image.

    Angle convention matches bays.yaml / corridor_camera_sim:
    0 rad ~ horizontal right, increasing toward vertical-up on gauge.
    """
    if bgr is None or bgr.size == 0:
        return None

    h, w = bgr.shape[:2]
    roi = bgr[int(h * 0.12) : int(h * 0.88), int(w * 0.04) : int(w * 0.58)]
    if roi.size == 0:
        return None

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.bitwise_or(
        cv2.inRange(hsv, (0, 80, 70), (12, 255, 255)),
        cv2.inRange(hsv, (165, 80, 70), (180, 255, 255)),
    )
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    ys, xs = np.where(mask > 0)
    if len(xs) < 15:
        return None

    cx = int(roi.shape[1] * 0.42)
    cy = int(roi.shape[0] * 0.52)
    dists = (xs.astype(np.float64) - cx) ** 2 + (ys.astype(np.float64) - cy) ** 2
    tip = int(np.argmax(dists))
    tx, ty = int(xs[tip]), int(ys[tip])
    return math.atan2(-(ty - cy), tx - cx)
