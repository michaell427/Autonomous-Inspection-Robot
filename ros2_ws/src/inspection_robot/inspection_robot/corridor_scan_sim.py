"""Publish sensor_msgs/LaserScan for the corridor world (Windows headless fallback).

gpu_lidar crashes gz-sim headless on Windows; this 2D raycast matches corridor.sdf walls
so SLAM/Nav2 can be developed against /scan + /odom until ros_gz + real lidar work.
"""

from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

# corridor.sdf: walls at y=±2.0, thickness 0.15, length 24 centered at x=12
WALL_Y_LEFT = 2.0 - 0.075
WALL_Y_RIGHT = -2.0 + 0.075
CORRIDOR_X_MIN = 0.0
CORRIDOR_X_MAX = 24.0
LIDAR_OFFSET_X = 0.10
LIDAR_OFFSET_Y = 0.0


def _yaw_from_odom(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _raycast_range(sx: float, sy: float, angle: float, r_max: float) -> float:
    dx = math.cos(angle)
    dy = math.sin(angle)
    best = r_max

    def try_hit(t: float) -> None:
        nonlocal best
        if t <= 1e-6 or t >= best:
            return
        best = t

    if abs(dy) > 1e-9:
        if dy > 0:
            try_hit((WALL_Y_LEFT - sy) / dy)
        else:
            try_hit((WALL_Y_RIGHT - sy) / dy)
    if abs(dx) > 1e-9:
        if dx > 0:
            try_hit((CORRIDOR_X_MAX - sx) / dx)
        else:
            try_hit((CORRIDOR_X_MIN - sx) / dx)

    return max(0.12, min(best, r_max))


class CorridorScanSim(Node):
    def __init__(self) -> None:
        super().__init__("corridor_scan_sim")
        self.declare_parameter("num_beams", 360)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("range_max", 12.0)
        self.declare_parameter("frame_id", "lidar_link")

        self._num_beams = int(self.get_parameter("num_beams").value)
        self._range_max = float(self.get_parameter("range_max").value)
        self._frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        rate = float(self.get_parameter("rate_hz").value)

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._have_pose = False

        self._pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_timer(1.0 / max(rate, 1.0), self._publish_scan)

        self.get_logger().info(
            "corridor_scan_sim: publishing /scan (2D raycast vs corridor walls)"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._yaw = _yaw_from_odom(msg)
        self._have_pose = True

    def _publish_scan(self) -> None:
        if not self._have_pose:
            return

        n = max(self._num_beams, 1)
        angle_min = -math.pi
        angle_max = math.pi
        angle_increment = (angle_max - angle_min) / n

        lx = self._x + math.cos(self._yaw) * LIDAR_OFFSET_X - math.sin(self._yaw) * LIDAR_OFFSET_Y
        ly = self._y + math.sin(self._yaw) * LIDAR_OFFSET_X + math.cos(self._yaw) * LIDAR_OFFSET_Y

        ranges = []
        for i in range(n):
            bearing = angle_min + i * angle_increment
            world_angle = self._yaw + bearing
            ranges.append(_raycast_range(lx, ly, world_angle, self._range_max))

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = angle_increment
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / max(float(self.get_parameter("rate_hz").value), 1.0)
        msg.range_min = 0.12
        msg.range_max = self._range_max
        msg.ranges = ranges
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = CorridorScanSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
