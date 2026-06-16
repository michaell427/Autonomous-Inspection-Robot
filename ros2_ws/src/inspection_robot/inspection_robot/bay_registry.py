"""Record bay poses when QR is first seen (discovery pass)."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Int32

from inspection_robot.corridor_config import load_corridor
from inspection_robot.mission_types import yaw_from_odom_q


@dataclass
class RegisteredBay:
    bay_id: int
    x: float
    y: float
    yaw: float


class BayRegistry(Node):
    def __init__(self) -> None:
        super().__init__("bay_registry")
        self.declare_parameter("registry_file", "")
        self.declare_parameter("corridor_file", "")
        path = self.get_parameter("registry_file").get_parameter_value().string_value
        corridor_path = self.get_parameter("corridor_file").get_parameter_value().string_value
        self._registry_path = Path(path) if path else Path("logs/discovered_bays.yaml")
        self._qr_offset = load_corridor(corridor_path).qr_registration_offset_x

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._have_pose = False
        self._bays: Dict[int, RegisteredBay] = {}

        self._pub_count = self.create_publisher(Int32, "discovery/bay_count", 10)
        self.create_subscription(Int32, "perception/qr_bay_id", self._on_qr, 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)

        self.get_logger().info(f"bay_registry: saving to {self._registry_path}")

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._x = float(p.x)
        self._y = float(p.y)
        self._yaw = yaw_from_odom_q(q.w, q.x, q.y, q.z)
        self._have_pose = True

    def _on_qr(self, msg: Int32) -> None:
        if not self._have_pose:
            return
        bay_id = int(msg.data)
        if bay_id in self._bays:
            return
        entry = RegisteredBay(bay_id=bay_id, x=self._x, y=self._y, yaw=self._yaw)
        self._bays[bay_id] = entry
        self._save()
        count = Int32()
        count.data = len(self._bays)
        self._pub_count.publish(count)
        stop_x = entry.x + self._qr_offset
        line = (
            f"Registered bay {bay_id} QR at x={entry.x:.2f} "
            f"(stop x={stop_x:.2f}) y={entry.y:.2f} yaw={entry.yaw:.2f}"
        )
        self.get_logger().info(line)
        print(line, flush=True)

    def _save(self) -> None:
        self._registry_path.parent.mkdir(parents=True, exist_ok=True)
        rows: List[dict] = [
            {
                "id": b.bay_id,
                "x": round(b.x, 3),
                "y": round(b.y, 3),
                "yaw": round(b.yaw, 3),
            }
            for b in sorted(self._bays.values(), key=lambda x: x.bay_id)
        ]
        payload = {
            "discovered_at": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC"),
            "bays": rows,
        }
        self._registry_path.write_text(
            yaml.safe_dump(payload, sort_keys=False),
            encoding="utf-8",
        )


def main() -> None:
    rclpy.init()
    node = BayRegistry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
