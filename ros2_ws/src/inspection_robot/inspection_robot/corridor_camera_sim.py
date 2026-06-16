"""Publish /camera/image_raw from a side-facing panel view (Windows interim).

Renders gauge + QR with OpenCV when the robot is near a bay - same role as
corridor_scan_sim for lidar until Gazebo camera + ros_gz work headless.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class CorridorCameraSim(Node):
    def __init__(self) -> None:
        super().__init__("corridor_camera_sim")
        self.declare_parameter("bays_file", "")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("view_range_x", 1.1)

        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        self._bays = self._load_bays(bays_path)
        self._w = int(self.get_parameter("width").value)
        self._h = int(self.get_parameter("height").value)
        self._frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self._view_range = float(self.get_parameter("view_range_x").value)
        rate = float(self.get_parameter("rate_hz").value)

        self._x = 1.0
        self._have_pose = False
        self._qr_mats = self._build_qr_mats()

        self._pub_img = self.create_publisher(Image, "camera/image_raw", 10)
        self._pub_info = self.create_publisher(CameraInfo, "camera/camera_info", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_timer(1.0 / max(rate, 1.0), self._publish)

        self.get_logger().info(
            f"corridor_camera_sim: {self._w}x{self._h} on /camera/image_raw "
            f"({len(self._bays)} bays)"
        )

    def _load_bays(self, path_str: str) -> List[Tuple[int, float, float]]:
        if not path_str:
            return []
        data = yaml.safe_load(Path(path_str).read_text(encoding="utf-8"))
        bays: List[Tuple[int, float, float]] = []
        for entry in data.get("bays", []):
            if "needle_angle_rad" not in entry:
                continue
            bays.append(
                (
                    int(entry["id"]),
                    float(entry["x"]),
                    float(entry["needle_angle_rad"]),
                )
            )
        return bays

    def _build_qr_mats(self) -> Dict[int, np.ndarray]:
        encoder = cv2.QRCodeEncoder_create()
        mats: Dict[int, np.ndarray] = {}
        for bay_id, _, _ in self._bays:
            mats[bay_id] = encoder.encode(f"BAY-{bay_id}")
        return mats

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._have_pose = True

    def _active_bay(self) -> Tuple[int | None, float | None]:
        best_id = None
        best_needle = None
        best_dist = self._view_range
        for bay_id, bx, needle in self._bays:
            dist = abs(self._x - bx)
            if dist < best_dist:
                best_dist = dist
                best_id = bay_id
                best_needle = needle
        return best_id, best_needle

    def _publish(self) -> None:
        if not self._have_pose:
            return
        bay_id, needle = self._active_bay()
        frame = self._render(bay_id, needle)
        stamp = self.get_clock().now().to_msg()
        img_msg = Image()
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self._frame_id
        img_msg.height = self._h
        img_msg.width = self._w
        img_msg.encoding = "bgr8"
        img_msg.is_bigendian = 0
        img_msg.step = self._w * 3
        img_msg.data = frame.tobytes()
        self._pub_img.publish(img_msg)

        info = CameraInfo()
        info.header = img_msg.header
        info.width = self._w
        info.height = self._h
        info.k = [500.0, 0.0, self._w / 2, 0.0, 500.0, self._h / 2, 0.0, 0.0, 1.0]
        self._pub_info.publish(info)

    def _render(self, bay_id: int | None, needle_rad: float | None) -> np.ndarray:
        frame = np.full((self._h, self._w, 3), 40, dtype=np.uint8)
        if bay_id is None or needle_rad is None:
            cv2.putText(
                frame,
                "no bay in view",
                (40, self._h // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (120, 120, 120),
                2,
            )
            return frame

        frame[:] = (210, 220, 230)
        cx, cy = int(self._w * 0.28), int(self._h * 0.52)
        radius = int(min(self._w, self._h) * 0.22)
        cv2.circle(frame, (cx, cy), radius, (60, 60, 60), 2)
        cv2.circle(frame, (cx, cy), 4, (30, 30, 30), -1)
        tip_x = int(cx + radius * 0.78 * math.cos(needle_rad))
        tip_y = int(cy - radius * 0.78 * math.sin(needle_rad))
        cv2.line(frame, (cx, cy), (tip_x, tip_y), (0, 0, 220), 4)

        qr = self._qr_mats.get(bay_id)
        if qr is not None:
            side = int(self._h * 0.28)
            pad = max(12, side // 8)
            qr_gray = cv2.resize(qr, (side, side), interpolation=cv2.INTER_NEAREST)
            tile = np.full((side + 2 * pad, side + 2 * pad, 3), 255, dtype=np.uint8)
            tile[pad : pad + side, pad : pad + side] = cv2.cvtColor(
                qr_gray, cv2.COLOR_GRAY2BGR
            )
            x0 = self._w - tile.shape[1] - 24
            y0 = int(self._h * 0.32)
            frame[y0 : y0 + tile.shape[0], x0 : x0 + tile.shape[1]] = tile

        cv2.putText(
            frame,
            f"Bay {bay_id}",
            (20, 36),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (40, 40, 40),
            2,
        )
        return frame


def main() -> None:
    rclpy.init()
    node = CorridorCameraSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
