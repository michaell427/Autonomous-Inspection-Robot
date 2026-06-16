"""Publish saved PGM maps on /map without GraphicsMagick or lifecycle (Windows)."""

from __future__ import annotations

import math
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def _load_pgm(path: Path) -> tuple[int, int, bytes]:
    raw = path.read_bytes()
    if not raw.startswith(b"P5"):
        raise ValueError(f"Expected binary PGM (P5), got: {path}")
    offset = 2
    while offset < len(raw):
        while offset < len(raw) and raw[offset] in b" \t\r\n":
            offset += 1
        if offset < len(raw) and raw[offset] == ord("#"):
            while offset < len(raw) and raw[offset] != ord("\n"):
                offset += 1
            continue
        break
    end = offset
    while end < len(raw) and raw[end] not in b" \t\r\n":
        end += 1
    width = int(raw[offset:end])
    offset = end
    while offset < len(raw) and raw[offset] in b" \t\r\n":
        offset += 1
    end = offset
    while end < len(raw) and raw[end] not in b" \t\r\n":
        end += 1
    height = int(raw[offset:end])
    offset = end
    while offset < len(raw) and raw[offset] in b" \t\r\n":
        offset += 1
    end = offset
    while end < len(raw) and raw[end] not in b" \t\r\n":
        end += 1
    maxval = int(raw[offset:end])
    if maxval != 255:
        raise ValueError(f"Unsupported PGM maxval {maxval} in {path}")
    offset = end
    while offset < len(raw) and raw[offset] in b" \t\r\n":
        offset += 1
    pixels = raw[offset : offset + width * height]
    if len(pixels) != width * height:
        raise ValueError(f"PGM size mismatch in {path}")
    return width, height, pixels


def load_occupancy_grid(yaml_path: str) -> OccupancyGrid:
    yaml_file = Path(yaml_path).resolve()
    meta = yaml.safe_load(yaml_file.read_text(encoding="utf-8"))
    image_name = str(meta["image"])
    image_path = Path(image_name)
    if not image_path.is_absolute():
        image_path = (yaml_file.parent / image_name).resolve()

    width, height, pixels = _load_pgm(image_path)
    resolution = float(meta["resolution"])
    origin = meta["origin"]
    negate = int(meta.get("negate", 0))
    occupied_thresh = float(meta.get("occupied_thresh", 0.65))
    free_thresh = float(meta.get("free_thresh", 0.25))

    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info.resolution = resolution
    msg.info.width = width
    msg.info.height = height
    msg.info.origin.position.x = float(origin[0])
    msg.info.origin.position.y = float(origin[1])
    msg.info.origin.position.z = float(origin[2]) if len(origin) > 2 else 0.0
    yaw = float(origin[3]) if len(origin) > 3 else 0.0
    msg.info.origin.orientation.z = math.sin(yaw / 2.0)
    msg.info.origin.orientation.w = math.cos(yaw / 2.0)

    data: list[int] = []
    for row in range(height - 1, -1, -1):
        for col in range(width):
            pixel = pixels[row * width + col]
            normalized = pixel / 255.0
            if not negate:
                normalized = 1.0 - normalized
            if normalized >= occupied_thresh:
                data.append(100)
            elif normalized <= free_thresh:
                data.append(0)
            else:
                data.append(-1)
    msg.data = data
    return msg


class PgmMapServer(Node):
    def __init__(self) -> None:
        super().__init__("map_server")
        self.declare_parameter("yaml_filename", "")
        self.declare_parameter("frame_id", "map")
        yaml_path = self.get_parameter("yaml_filename").get_parameter_value().string_value
        if not yaml_path:
            raise RuntimeError("yaml_filename parameter is required")
        frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self._map_msg = load_occupancy_grid(yaml_path)
        self._map_msg.header.frame_id = frame_id

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._publisher = self.create_publisher(OccupancyGrid, "map", qos)
        self._map_msg.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(self._map_msg)
        self.get_logger().info(
            f"Published {self._map_msg.info.width}x{self._map_msg.info.height} "
            f"map from {yaml_path} on /map (latched)"
        )


def main() -> None:
    rclpy.init()
    node = PgmMapServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
