"""Shared mission layout types."""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class NavTuning:
    goal_tolerance: float = 0.35
    lineup_tolerance: float = 0.10
    panel_position_tolerance: float = 0.18
    yaw_tolerance: float = 0.25
    panel_yaw_tolerance: float = 0.08
    turn_threshold_rad: float = 0.35
    rotate_stop_rad: float = 0.03
    drive_stop_m: float = 0.03
    cross_track_stop_m: float = 0.02
    cross_track_gain: float = 1.2
    max_cross_track_angular: float = 0.35


@dataclass
class Layout:
    patrol_y: float = 0.0
    patrol_yaw: float = 0.0
    bay_y: float = 1.55
    approach_y: float = 0.75
    panel_approach_y: float = 1.05
    approach_yaw: float = math.pi / 2
    switch_offset_x: float = -0.15
    navigation: NavTuning = field(default_factory=NavTuning)


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_odom_q(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
