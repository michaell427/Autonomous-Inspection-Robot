"""Save the latest /map to map.pgm + map.yaml (Nav2 / map_server format)."""

from __future__ import annotations

import argparse
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
class MapSaver(Node):
    def __init__(self, out_dir: Path) -> None:
        super().__init__("save_map")
        self._out_dir = out_dir
        self._saved = False
        self.create_subscription(OccupancyGrid, "map", self._on_map, 10)

    def _on_map(self, msg: OccupancyGrid) -> None:
        if self._saved:
            return
        self._saved = True
        out_dir = self._out_dir
        out_dir.mkdir(parents=True, exist_ok=True)
        pgm_path = out_dir / "map.pgm"
        yaml_path = out_dir / "map.yaml"

        w = msg.info.width
        h = msg.info.height
        rows = []
        for y in range(h - 1, -1, -1):
            row = bytearray()
            for x in range(w):
                v = msg.data[y * w + x]
                if v < 0:
                    row.append(205)
                elif v >= 50:
                    row.append(0)
                else:
                    row.append(254)
            rows.append(bytes(row))

        header = f"P5\n{w} {h}\n255\n".encode("ascii")
        pgm_path.write_bytes(header + b"".join(rows))

        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        yaml_path.write_text(
            "\n".join(
                [
                    f"image: {pgm_path.name}",
                    f"resolution: {msg.info.resolution}",
                    f"origin: [{ox}, {oy}, 0.0]",
                    "negate: 0",
                    "occupied_thresh: 0.65",
                    "free_thresh: 0.25",
                    "",
                ]
            ),
            encoding="utf-8",
        )
        self.get_logger().info(f"Saved map to {out_dir}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("maps"),
        help="Output directory for map.pgm and map.yaml",
    )
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MapSaver(args.output)
    try:
        for _ in range(60):
            rclpy.spin_once(node, timeout_sec=1.0)
            if node._saved:
                break
        if not node._saved:
            node.get_logger().error("No /map received. Is simple_slam running?")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
