"""RViz markers for corridor bays (gauge, switch, approach pose)."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List, Optional

import rclpy
import yaml
from geometry_msgs.msg import Point, Vector3
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Int32, String
from visualization_msgs.msg import Marker, MarkerArray


def _color(r: float, g: float, b: float, a: float = 0.85) -> ColorRGBA:
    c = ColorRGBA()
    c.r, c.g, c.b, c.a = r, g, b, a
    return c


def _box_marker(
    mid: int,
    frame: str,
    pos: Point,
    size: Vector3,
    color: ColorRGBA,
    ns: str,
) -> Marker:
    m = Marker()
    m.header.frame_id = frame
    m.ns = ns
    m.id = mid
    m.type = Marker.CUBE
    m.action = Marker.ADD
    m.pose.position = pos
    m.pose.orientation.w = 1.0
    m.scale = size
    m.color = color
    m.lifetime.sec = 0
    return m


class BayMarkers(Node):
    def __init__(self) -> None:
        super().__init__("bay_markers")
        self.declare_parameter("bays_file", "")
        self.declare_parameter("frame_id", "map")

        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        self._frame = self.get_parameter("frame_id").get_parameter_value().string_value
        self._bays, self._layout = self._load(bays_path)
        self._active_bay: Optional[int] = None
        self._active_mode = ""

        self._pub = self.create_publisher(MarkerArray, "bay_markers", 10)
        self.create_subscription(Int32, "perception/scan_bay", self._on_scan, 10)
        self.create_subscription(Int32, "manipulation/flip_switch", self._on_flip, 10)
        self.create_subscription(Int32, "mission/active_bay", self._on_active_bay, 10)
        self.create_subscription(String, "mission/bay_phase", self._on_phase, 10)
        self.create_timer(0.5, self._publish)

        self.get_logger().info(f"bay_markers: {len(self._bays)} bays on /bay_markers")

    def _load(self, path_str: str) -> tuple[List[dict], dict]:
        default_layout = {
            "patrol_y": 0.0,
            "bay_y": 1.55,
            "switch_offset_x": -0.15,
            "gauge_z": 1.2,
            "switch_z": 0.85,
            "qr_offset_x": 0.2,
            "qr_z": 0.9,
            "approach_y": 0.75,
        }
        if not path_str:
            return [], default_layout
        data = yaml.safe_load(Path(path_str).read_text(encoding="utf-8"))
        layout = {**default_layout, **(data.get("layout") or {})}
        return list(data.get("bays", [])), layout

    def _on_scan(self, msg: Int32) -> None:
        self._active_bay = int(msg.data)
        self._active_mode = "scan"
        self._publish()

    def _on_flip(self, msg: Int32) -> None:
        self._active_bay = int(msg.data)
        self._active_mode = "flip"
        self._publish()

    def _on_active_bay(self, msg: Int32) -> None:
        if msg.data < 0:
            self._active_bay = None
        else:
            self._active_bay = int(msg.data)
        self._publish()

    def _on_phase(self, msg: String) -> None:
        self._active_mode = msg.data
        self._publish()

    def _publish(self) -> None:
        if not self._bays:
            return
        stamp = self.get_clock().now().to_msg()
        markers: List[Marker] = []
        ly = self._layout

        for entry in self._bays:
            bid = int(entry["id"])
            bx = float(entry["x"])
            anomalous = bool(entry.get("anomalous", False))
            active = bid == self._active_bay
            scale_boost = 1.25 if active else 1.0

            gauge_color = _color(0.9, 0.2, 0.15) if anomalous else _color(0.2, 0.75, 0.25)
            if active and self._active_mode == "scan":
                gauge_color = _color(1.0, 0.85, 0.1, 0.95)

            gp = Point(x=bx, y=float(ly["bay_y"]), z=float(ly["gauge_z"]))
            gs = Vector3(x=0.5 * scale_boost, y=0.08, z=0.5 * scale_boost)
            gm = _box_marker(bid * 10, self._frame, gp, gs, gauge_color, "gauge")
            gm.header.stamp = stamp
            markers.append(gm)

            sp = Point(
                x=bx + float(ly["switch_offset_x"]),
                y=float(ly["bay_y"]),
                z=float(ly["switch_z"]),
            )
            switch_color = _color(0.9, 0.75, 0.1, 0.95) if active and self._active_mode == "flip" else _color(0.35, 0.35, 0.4)
            ss = Vector3(x=0.2 * scale_boost, y=0.06, z=0.25 * scale_boost)
            sm = _box_marker(bid * 10 + 1, self._frame, sp, ss, switch_color, "switch")
            sm.header.stamp = stamp
            markers.append(sm)

            qp = Point(
                x=bx + float(ly["qr_offset_x"]),
                y=float(ly["bay_y"]),
                z=float(ly["qr_z"]),
            )
            qs = Vector3(x=0.15, y=0.03, z=0.15)
            qm = _box_marker(bid * 10 + 2, self._frame, qp, qs, _color(0.1, 0.1, 0.1), "qr")
            qm.header.stamp = stamp
            markers.append(qm)

            ap = Point(x=bx, y=float(ly["approach_y"]), z=0.15)
            ac = _color(0.2, 0.5, 0.95, 0.5) if anomalous else _color(0.4, 0.4, 0.4, 0.25)
            if active and self._active_mode in ("approach", "flip", "retreat"):
                ac = _color(0.2, 0.6, 1.0, 0.9)
            am = _box_marker(bid * 10 + 3, self._frame, ap, Vector3(x=0.35, y=0.35, z=0.05), ac, "approach")
            am.header.stamp = stamp
            markers.append(am)

            label_id = bid * 10 + 4
            tm = Marker()
            tm.header.stamp = stamp
            tm.header.frame_id = self._frame
            tm.ns = "label"
            tm.id = label_id
            tm.type = Marker.TEXT_VIEW_FACING
            tm.action = Marker.ADD
            tm.pose.position = Point(x=bx, y=float(ly["bay_y"]) + 0.35, z=1.55)
            tm.pose.orientation.w = 1.0
            tm.scale.z = 0.25
            tm.color = _color(1.0, 1.0, 1.0)
            status = "ALERT" if anomalous else "OK"
            tm.text = f"Bay {bid} ({status})"
            markers.append(tm)

        arr = MarkerArray()
        arr.markers = markers
        self._pub.publish(arr)


def main() -> None:
    rclpy.init()
    node = BayMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
