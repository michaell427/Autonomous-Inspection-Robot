"""Map gauge needle angle (rad) to PSI using linear calibration."""

from __future__ import annotations


def needle_angle_to_psi(
    angle_rad: float,
    angle_min_rad: float,
    psi_min: float,
    angle_max_rad: float,
    psi_max: float,
) -> float:
    span = angle_max_rad - angle_min_rad
    if span <= 0.0:
        return psi_min
    t = (angle_rad - angle_min_rad) / span
    return psi_min + t * (psi_max - psi_min)
