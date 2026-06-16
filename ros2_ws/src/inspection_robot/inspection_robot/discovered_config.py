"""Load pass-2 inspection config from discovery registry + corridor policy."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import List

import yaml

from inspection_robot.corridor_config import load_corridor
from inspection_robot.mission_types import Layout


@dataclass
class DiscoveredBay:
    bay_id: int
    x: float
    y: float
    yaw: float


@dataclass
class InspectionConfig:
    bays: List[DiscoveredBay]
    threshold_psi: float
    exit_x: float
    layout: Layout


def load_inspection(registry_path: str, corridor_path: str) -> InspectionConfig:
    reg = yaml.safe_load(Path(registry_path).read_text(encoding="utf-8"))
    corridor = load_corridor(corridor_path)
    bays = [
        DiscoveredBay(
            bay_id=int(entry["id"]),
            x=float(entry["x"]) + corridor.qr_registration_offset_x,
            y=float(entry.get("y", corridor.layout.patrol_y)),
            yaw=float(entry.get("yaw", corridor.layout.patrol_yaw)),
        )
        for entry in reg.get("bays", [])
    ]
    bays.sort(key=lambda b: b.bay_id)
    if not bays:
        raise ValueError(f"No bays in registry: {registry_path}")
    return InspectionConfig(
        bays=bays,
        threshold_psi=corridor.threshold_psi,
        exit_x=corridor.exit_x,
        layout=corridor.layout,
    )
