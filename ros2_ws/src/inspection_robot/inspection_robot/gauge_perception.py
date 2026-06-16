"""Gauge reader: vision (camera) or config fallback -> PSI."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Optional

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Int32

from inspection_robot.gauge_math import needle_angle_to_psi
from inspection_robot.gauge_vision import detect_needle_angle_rad
from inspection_robot.image_utils import image_to_bgr


class GaugePerception(Node):
    def __init__(self) -> None:
        super().__init__("gauge_perception")
        self.declare_parameter("bays_file", "")
        self.declare_parameter("use_vision", True)
        self.declare_parameter("sim_fallback", True)

        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        self._use_vision = bool(self.get_parameter("use_vision").value)
        self._sim_fallback = bool(self.get_parameter("sim_fallback").value)
        self._needles, cal = self._load_bays(bays_path)
        self._angle_min = cal["angle_min_rad"]
        self._psi_min = cal["psi_min"]
        self._angle_max = cal["angle_max_rad"]
        self._psi_max = cal["psi_max"]

        self._latest_image: Optional[Image] = None

        self._pub_psi = self.create_publisher(Float32, "perception/gauge_psi", 10)
        self._pub_bay = self.create_publisher(Int32, "perception/gauge_bay_id", 10)
        self.create_subscription(Int32, "perception/scan_bay", self._on_scan, 10)
        if self._use_vision:
            self.create_subscription(Image, "camera/image_raw", self._on_image, 10)

        mode = "vision (/camera/image_raw)" if self._use_vision else "config (bays.yaml)"
        self.get_logger().info(f"gauge_perception: {len(self._needles)} bays, mode={mode}")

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

    def _on_image(self, msg: Image) -> None:
        self._latest_image = msg

    def _angle_from_vision(self) -> Optional[float]:
        if self._latest_image is None:
            return None
        bgr = image_to_bgr(self._latest_image)
        if bgr is None:
            return None
        return detect_needle_angle_rad(bgr)

    def _on_scan(self, msg: Int32) -> None:
        bay_id = int(msg.data)
        angle: Optional[float] = None
        source = "config"

        if self._use_vision:
            angle = self._angle_from_vision()
            if angle is not None:
                source = "vision"
            elif self._sim_fallback:
                angle = self._needles.get(bay_id)
                source = "config-fallback"
        else:
            angle = self._needles.get(bay_id)

        if angle is None:
            self.get_logger().warn(f"No gauge reading for bay {bay_id}")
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
        line = f"Gauge bay {bay_id} [{source}]: needle {angle:.2f} rad -> {psi:.1f} PSI"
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
