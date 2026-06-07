"""2D occupancy-grid mapping from /scan + /odom (Windows interim; no slam_toolbox on Kilted)."""

from __future__ import annotations

import math
from typing import List, Tuple

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

FREE_DELTA = -4
OCC_DELTA = 15
HIT_MAX = 80
MISS_MIN = -20


def _yaw_from_odom(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _bresenham(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    cells: List[Tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy
    return cells


class SimpleSlam(Node):
    def __init__(self) -> None:
        super().__init__("simple_slam")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("origin_x", -1.0)
        self.declare_parameter("origin_y", -2.5)
        self.declare_parameter("width_m", 26.0)
        self.declare_parameter("height_m", 5.0)
        self.declare_parameter("lidar_offset_x", 0.10)
        self.declare_parameter("lidar_offset_y", 0.0)
        self.declare_parameter("map_publish_hz", 2.0)

        res = float(self.get_parameter("resolution").value)
        ox = float(self.get_parameter("origin_x").value)
        oy = float(self.get_parameter("origin_y").value)
        wm = float(self.get_parameter("width_m").value)
        hm = float(self.get_parameter("height_m").value)

        self._map_frame = self.get_parameter("map_frame").get_parameter_value().string_value
        self._res = res
        self._ox = ox
        self._oy = oy
        self._w = max(int(wm / res), 1)
        self._h = max(int(hm / res), 1)
        self._lidar_dx = float(self.get_parameter("lidar_offset_x").value)
        self._lidar_dy = float(self.get_parameter("lidar_offset_y").value)

        self._log_odds = [0] * (self._w * self._h)
        self._rx = 1.0
        self._ry = 0.0
        self._ryaw = 0.0
        self._have_pose = False

        self._pub_map = self.create_publisher(OccupancyGrid, "map", 1)
        self.create_subscription(LaserScan, "scan", self._on_scan, 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        hz = float(self.get_parameter("map_publish_hz").value)
        self.create_timer(1.0 / max(hz, 0.5), self._publish_map)

        self.get_logger().info(
            f"simple_slam: {self._w}x{self._h} cells @ {res}m, frame={self._map_frame}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._rx = float(msg.pose.pose.position.x)
        self._ry = float(msg.pose.pose.position.y)
        self._ryaw = _yaw_from_odom(msg)
        self._have_pose = True

    def _world_to_cell(self, wx: float, wy: float) -> Tuple[int, int] | None:
        cx = int((wx - self._ox) / self._res)
        cy = int((wy - self._oy) / self._res)
        if 0 <= cx < self._w and 0 <= cy < self._h:
            return cx, cy
        return None

    def _cell_index(self, cx: int, cy: int) -> int:
        return cy * self._w + cx

    def _mark_cell(self, cx: int, cy: int, delta: int) -> None:
        idx = self._cell_index(cx, cy)
        self._log_odds[idx] = max(MISS_MIN, min(HIT_MAX, self._log_odds[idx] + delta))

    def _on_scan(self, msg: LaserScan) -> None:
        if not self._have_pose:
            return

        lx = self._rx + math.cos(self._ryaw) * self._lidar_dx - math.sin(self._ryaw) * self._lidar_dy
        ly = self._ry + math.sin(self._ryaw) * self._lidar_dx + math.cos(self._ryaw) * self._lidar_dy
        n = len(msg.ranges)
        if n == 0:
            return

        start = self._world_to_cell(lx, ly)
        if start is None:
            return
        cx0, cy0 = start

        for i, rng in enumerate(msg.ranges):
            if not math.isfinite(rng) or rng < msg.range_min or rng > msg.range_max:
                continue
            bearing = msg.angle_min + i * msg.angle_increment
            angle = self._ryaw + bearing
            ex = lx + rng * math.cos(angle)
            ey = ly + rng * math.sin(angle)
            end = self._world_to_cell(ex, ey)
            if end is None:
                continue
            cx1, cy1 = end

            for cx, cy in _bresenham(cx0, cy0, cx1, cy1)[:-1]:
                self._mark_cell(cx, cy, FREE_DELTA)
            if rng < msg.range_max - 0.05:
                self._mark_cell(cx1, cy1, OCC_DELTA)

    def _publish_map(self) -> None:
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.info.resolution = self._res
        msg.info.width = self._w
        msg.info.height = self._h
        msg.info.origin.position.x = self._ox
        msg.info.origin.position.y = self._oy
        msg.info.origin.orientation.w = 1.0

        data: List[int] = []
        for lo in self._log_odds:
            if lo >= 25:
                data.append(100)
            elif lo <= -10:
                data.append(0)
            else:
                data.append(-1)
        msg.data = data
        self._pub_map.publish(msg)


def main() -> None:
    rclpy.init()
    node = SimpleSlam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
