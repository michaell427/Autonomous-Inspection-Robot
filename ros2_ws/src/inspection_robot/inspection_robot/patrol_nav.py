"""Waypoint patrol using /odom (Windows interim until Nav2 is available)."""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Tuple

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def _yaw_from_odom(msg: Odometry) -> float:
    q = msg.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PatrolNav(Node):
    def __init__(self) -> None:
        super().__init__("patrol_nav")
        self.declare_parameter("waypoints_file", "")
        self.declare_parameter("goal_tolerance", 0.35)
        self.declare_parameter("yaw_tolerance", 0.25)
        self.declare_parameter("max_linear", 0.2)
        self.declare_parameter("max_angular", 0.6)
        self.declare_parameter("k_linear", 0.8)
        self.declare_parameter("k_angular", 1.5)
        self.declare_parameter("dwell_sec", 1.0)
        self.declare_parameter("loop", False)

        wp_path = self.get_parameter("waypoints_file").get_parameter_value().string_value
        self._waypoints = self._load_waypoints(wp_path)
        self._goal_tol = float(self.get_parameter("goal_tolerance").value)
        self._yaw_tol = float(self.get_parameter("yaw_tolerance").value)
        self._max_lin = float(self.get_parameter("max_linear").value)
        self._max_ang = float(self.get_parameter("max_angular").value)
        self._k_lin = float(self.get_parameter("k_linear").value)
        self._k_ang = float(self.get_parameter("k_angular").value)
        self._dwell = float(self.get_parameter("dwell_sec").value)
        self._loop = bool(self.get_parameter("loop").value)

        self._x = 1.0
        self._y = 0.0
        self._yaw = 0.0
        self._have_pose = False
        self._index = 0
        self._dwell_until = None
        self._holding_final = False

        self._pub_cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_timer(0.1, self._control_step)

        msg = f"patrol_nav: {len(self._waypoints)} waypoints (x): " + " -> ".join(
            str(int(wp[0])) for wp in self._waypoints
        )
        self.get_logger().info(msg)
        print(msg, flush=True)

    def _load_waypoints(self, path_str: str) -> List[Tuple[float, float, float]]:
        if not path_str:
            return [(1.0, 0.0, 0.0), (12.0, 0.0, 0.0)]
        path = Path(path_str)
        if not path.is_file():
            self.get_logger().warn(f"Waypoints file missing: {path}")
            return [(1.0, 0.0, 0.0)]
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        points = []
        for wp in data.get("waypoints", []):
            points.append((float(wp["x"]), float(wp["y"]), float(wp.get("yaw", 0.0))))
        return points

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._yaw = _yaw_from_odom(msg)
        self._have_pose = True

    def _current_goal(self) -> Tuple[float, float, float]:
        return self._waypoints[self._index]

    def _advance_waypoint(self) -> None:
        self._index += 1
        if self._index >= len(self._waypoints):
            if self._loop:
                self._index = 0
                self.get_logger().info("Patrol loop restart")
            else:
                self._index = len(self._waypoints) - 1
                self.get_logger().info("Patrol complete — holding last waypoint")
        else:
            gx, gy, _ = self._current_goal()
            line = f"Next waypoint {self._index}: ({gx:.1f}, {gy:.1f})"
            self.get_logger().info(line)
            print(line, flush=True)

    def _control_step(self) -> None:
        if not self._have_pose or not self._waypoints:
            return

        now = self.get_clock().now()
        if self._dwell_until is not None:
            if now < self._dwell_until:
                self._pub_cmd.publish(Twist())
                return
            self._dwell_until = None
            self._advance_waypoint()

        if self._holding_final:
            self._pub_cmd.publish(Twist())
            return

        gx, gy, gyaw = self._current_goal()
        dx = gx - self._x
        dy = gy - self._y
        dist = math.hypot(dx, dy)

        if dist < self._goal_tol:
            yaw_err = _normalize_angle(gyaw - self._yaw)
            if abs(yaw_err) > self._yaw_tol:
                cmd = Twist()
                cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * yaw_err))
                self._pub_cmd.publish(cmd)
                return
            line = f"Reached waypoint {self._index} at ({gx:.1f}, {gy:.1f})"
            self.get_logger().info(line)
            print(line, flush=True)
            self._pub_cmd.publish(Twist())
            if self._index < len(self._waypoints) - 1 or self._loop:
                self._dwell_until = now + rclpy.duration.Duration(seconds=self._dwell)
            else:
                self.get_logger().info("Patrol complete - holding last waypoint")
                self._holding_final = True
            return

        target_heading = math.atan2(dy, dx)
        heading_err = _normalize_angle(target_heading - self._yaw)
        cmd = Twist()
        if abs(heading_err) > 0.35:
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        else:
            cmd.linear.x = max(0.0, min(self._max_lin, self._k_lin * dist))
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        self._pub_cmd.publish(cmd)


def main() -> None:
    rclpy.init()
    node = PatrolNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._pub_cmd.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
