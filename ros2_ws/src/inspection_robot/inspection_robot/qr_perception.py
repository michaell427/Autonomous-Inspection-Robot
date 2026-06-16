"""QR bay ID from camera vision or odom fallback."""

from __future__ import annotations

from pathlib import Path
from typing import List, Optional, Tuple

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

from inspection_robot.image_utils import image_to_bgr
from inspection_robot.qr_vision import decode_bay_id


class QrPerception(Node):
    def __init__(self) -> None:
        super().__init__("qr_perception")
        self.declare_parameter("bays_file", "")
        self.declare_parameter("use_vision", True)
        self.declare_parameter("bay_match_tolerance", 0.6)

        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        self._use_vision = bool(self.get_parameter("use_vision").value)
        self._match_tol = float(self.get_parameter("bay_match_tolerance").value)
        self._bays = self._load_bays(bays_path)

        self._x = 1.0
        self._have_pose = False
        self._last_bay: Optional[int] = None
        self._latest_image: Optional[Image] = None

        self._pub_bay = self.create_publisher(Int32, "perception/qr_bay_id", 10)
        if self._use_vision:
            self.create_subscription(Image, "camera/image_raw", self._on_image, 10)
            self.create_timer(0.2, self._publish_vision)
        else:
            self.create_subscription(Odometry, "odom", self._on_odom, 10)
            self.create_timer(0.2, self._publish_nearest)

        mode = "vision (/camera/image_raw)" if self._use_vision else "odom"
        self.get_logger().info(f"qr_perception: {len(self._bays)} bay tags, mode={mode}")

    def _load_bays(self, path_str: str) -> List[Tuple[int, float]]:
        if not path_str:
            return []
        data = yaml.safe_load(Path(path_str).read_text(encoding="utf-8"))
        return [(int(entry["id"]), float(entry["x"])) for entry in data.get("bays", [])]

    def _on_image(self, msg: Image) -> None:
        self._latest_image = msg

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._have_pose = True

    def _nearest_bay(self) -> Optional[int]:
        if not self._bays:
            return None
        best_id = None
        best_dist = self._match_tol
        for bay_id, bx in self._bays:
            dist = abs(self._x - bx)
            if dist < best_dist:
                best_dist = dist
                best_id = bay_id
        return best_id

    def _publish_bay(self, bay_id: int, source: str) -> None:
        if bay_id == self._last_bay:
            return
        self._last_bay = bay_id
        msg = Int32()
        msg.data = bay_id
        self._pub_bay.publish(msg)
        line = f"QR detected bay {bay_id} [{source}]"
        self.get_logger().info(line)
        print(line, flush=True)

    def _publish_vision(self) -> None:
        if self._latest_image is None:
            return
        bgr = image_to_bgr(self._latest_image)
        if bgr is None:
            return
        bay_id = decode_bay_id(bgr)
        if bay_id is not None:
            self._publish_bay(bay_id, "vision")

    def _publish_nearest(self) -> None:
        if not self._have_pose:
            return
        bay_id = self._nearest_bay()
        if bay_id is not None:
            self._publish_bay(bay_id, "odom")


def main() -> None:
    rclpy.init()
    node = QrPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
