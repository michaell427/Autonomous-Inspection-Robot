"""Load corridor layout + policy (no bay list)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

from inspection_robot.mission_types import Layout, NavTuning


@dataclass
class CorridorConfig:
    threshold_psi: float = 60.0
    exit_x: float = 22.0
    qr_registration_offset_x: float = 1.06
    layout: Layout = field(default_factory=Layout)


def load_corridor(path_str: str) -> CorridorConfig:
    if not path_str:
        return CorridorConfig()
    data = yaml.safe_load(Path(path_str).read_text(encoding="utf-8"))
    raw_layout = data.get("layout") or {}
    raw_nav = raw_layout.get("navigation") or {}
    nav_defaults = NavTuning()
    navigation = NavTuning(
        **{
            name: float(raw_nav.get(name, getattr(nav_defaults, name)))
            for name in NavTuning.__dataclass_fields__
        }
    )
    import math

    layout = Layout(
        patrol_y=float(raw_layout.get("patrol_y", 0.0)),
        patrol_yaw=float(raw_layout.get("patrol_yaw", 0.0)),
        bay_y=float(raw_layout.get("bay_y", 1.55)),
        approach_y=float(raw_layout.get("approach_y", 0.75)),
        panel_approach_y=float(raw_layout.get("panel_approach_y", 1.05)),
        approach_yaw=float(raw_layout.get("approach_yaw", math.pi / 2)),
        switch_offset_x=float(raw_layout.get("switch_offset_x", -0.15)),
        navigation=navigation,
    )
    return CorridorConfig(
        threshold_psi=float(data.get("threshold_psi", 60.0)),
        exit_x=float(data.get("exit_x", 22.0)),
        qr_registration_offset_x=float(data.get("qr_registration_offset_x", 1.06)),
        layout=layout,
    )
