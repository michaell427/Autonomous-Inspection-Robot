"""Gauge reader: needle angle from bay config -> PSI (sim stand-in for RGB-D vision)."""

from __future__ import annotations

from pathlib import Path
from typing import Dict

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import Float32, Int32

from inspection_robot.gauge_math import needle_angle_to_psi


class GaugePerception(Node):
    def __init__(self) -> None:
        super().__init__("gauge_perception")
        self.declare_parameter("bays_file", "")
        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        self._needles, cal = self._load_bays(bays_path)
        self._angle_min = cal["angle_min_rad"]
        self._psi_min = cal["psi_min"]
        self._angle_max = cal["angle_max_rad"]
        self._psi_max = cal["psi_max"]

        self._pub_psi = self.create_publisher(Float32, "perception/gauge_psi", 10)
        self._pub_bay = self.create_publisher(Int32, "perception/gauge_bay_id", 10)
        self.create_subscription(Int32, "perception/scan_bay", self._on_scan, 10)

        self.get_logger().info(
            f"gauge_perception: {len(self._needles)} bays (needle angle -> PSI, no camera yet)"
        )

    def _load_bays(self, path_str: str) -> tuple[Dict[int, float], dict]:
        default_cal = {
            "angle_min_rad": 0.3,
            "psi_min": 45.0,
            "angle_max_rad": 1.2,
            "psi_max": 82.0,
        }
        if not path_str:
            return {}, default_cal
        data = yaml.safe_load(Path(path_str).read_text(encoding="utf-8"))
        cal = {**default_cal, **(data.get("gauge_calibration") or {})}
        needles = {
            int(entry["id"]): float(entry["needle_angle_rad"])
            for entry in data.get("bays", [])
            if "needle_angle_rad" in entry
        }
        return needles, cal

    def _on_scan(self, msg: Int32) -> None:
        bay_id = int(msg.data)
        angle = self._needles.get(bay_id)
        if angle is None:
            self.get_logger().warn(f"No needle_angle_rad for bay {bay_id}")
            return
        psi = needle_angle_to_psi(
            angle,
            self._angle_min,
            self._psi_min,
            self._angle_max,
            self._psi_max,
        )
        out_psi = Float32()
        out_psi.data = float(psi)
        out_bay = Int32()
        out_bay.data = bay_id
        self._pub_psi.publish(out_psi)
        self._pub_bay.publish(out_bay)
        line = f"Gauge bay {bay_id}: needle {angle:.2f} rad -> {psi:.1f} PSI"
        self.get_logger().info(line)
        print(line, flush=True)


def main() -> None:
    rclpy.init()
    node = GaugePerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
