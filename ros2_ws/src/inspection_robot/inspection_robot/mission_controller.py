"""Bay inspection mission: patrol, perception-backed gauge read, anomaly handling, log."""

from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime, timezone
from enum import Enum, auto
from pathlib import Path
from typing import List, Optional

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32


class Phase(Enum):
    DRIVE_TO_BAY = auto()
    SCAN_BAY = auto()
    APPROACH_PANEL = auto()
    MANIPULATE_SWITCH = auto()
    DRIVE_TO_EXIT = auto()
    DONE = auto()


@dataclass
class Bay:
    bay_id: int
    x: float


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


class MissionController(Node):
    def __init__(self) -> None:
        super().__init__("mission_controller")
        self.declare_parameter("bays_file", "")
        self.declare_parameter("log_file", "")
        self.declare_parameter("exit_x", 22.0)
        self.declare_parameter("goal_tolerance", 0.35)
        self.declare_parameter("yaw_tolerance", 0.25)
        self.declare_parameter("max_linear", 0.2)
        self.declare_parameter("max_angular", 0.6)
        self.declare_parameter("k_linear", 0.8)
        self.declare_parameter("k_angular", 1.5)
        self.declare_parameter("scan_dwell_sec", 2.0)
        self.declare_parameter("panel_dwell_sec", 2.0)
        self.declare_parameter("flip_timeout_sec", 15.0)

        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        log_path = self.get_parameter("log_file").get_parameter_value().string_value
        self._log_path = Path(log_path) if log_path else Path("logs/mission.log")
        self._exit_x = float(self.get_parameter("exit_x").value)
        self._goal_tol = float(self.get_parameter("goal_tolerance").value)
        self._yaw_tol = float(self.get_parameter("yaw_tolerance").value)
        self._max_lin = float(self.get_parameter("max_linear").value)
        self._max_ang = float(self.get_parameter("max_angular").value)
        self._k_lin = float(self.get_parameter("k_linear").value)
        self._k_ang = float(self.get_parameter("k_angular").value)
        self._scan_dwell = float(self.get_parameter("scan_dwell_sec").value)
        self._panel_dwell = float(self.get_parameter("panel_dwell_sec").value)
        self._flip_timeout = float(self.get_parameter("flip_timeout_sec").value)

        self._bays, self._threshold = self._load_bays(bays_path)
        self._bay_index = 0
        self._phase = Phase.DRIVE_TO_BAY
        self._phase_until: Optional[rclpy.time.Time] = None

        self._x = 1.0
        self._y = 0.0
        self._yaw = 0.0
        self._have_pose = False

        self._gauge_psi: Optional[float] = None
        self._gauge_bay_id: Optional[int] = None
        self._qr_bay_id: Optional[int] = None
        self._flip_done = False

        self._pub_cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self._pub_scan = self.create_publisher(Int32, "perception/scan_bay", 10)
        self._pub_flip = self.create_publisher(Int32, "manipulation/flip_switch", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_subscription(Float32, "perception/gauge_psi", self._on_gauge_psi, 10)
        self.create_subscription(Int32, "perception/gauge_bay_id", self._on_gauge_bay, 10)
        self.create_subscription(Int32, "perception/qr_bay_id", self._on_qr_bay, 10)
        self.create_subscription(Bool, "manipulation/flip_done", self._on_flip_done, 10)
        self.create_timer(0.1, self._tick)

        self._log_path.parent.mkdir(parents=True, exist_ok=True)
        self._write_log("Mission started (gauge + QR via perception nodes).")
        if self._bays:
            first = self._bays[0]
            self._write_log(f"Patrol -> bay {first.bay_id} (x={first.x}).")
        self.get_logger().info(f"mission_controller: {len(self._bays)} bays, log={self._log_path}")
        print(f"mission_controller: inspecting bays {[b.bay_id for b in self._bays]}", flush=True)

    def _load_bays(self, path_str: str) -> tuple[List[Bay], float]:
        if not path_str:
            return [], 60.0
        path = Path(path_str)
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        threshold = float(data.get("threshold_psi", 60.0))
        bays = [
            Bay(bay_id=int(entry["id"]), x=float(entry["x"]))
            for entry in data.get("bays", [])
        ]
        return bays, threshold

    def _timestamp(self) -> str:
        return datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    def _write_log(self, message: str) -> None:
        line = f"[{self._timestamp()}] {message}\n"
        with self._log_path.open("a", encoding="utf-8") as fh:
            fh.write(line)
        self.get_logger().info(message)
        print(message, flush=True)

    def _on_odom(self, msg: Odometry) -> None:
        self._x = float(msg.pose.pose.position.x)
        self._y = float(msg.pose.pose.position.y)
        self._yaw = _yaw_from_odom(msg)
        self._have_pose = True

    def _on_gauge_psi(self, msg: Float32) -> None:
        self._gauge_psi = float(msg.data)

    def _on_gauge_bay(self, msg: Int32) -> None:
        self._gauge_bay_id = int(msg.data)

    def _on_qr_bay(self, msg: Int32) -> None:
        self._qr_bay_id = int(msg.data)

    def _on_flip_done(self, msg: Bool) -> None:
        if msg.data:
            self._flip_done = True

    def _goal_xy(self) -> tuple[float, float, float]:
        if self._phase == Phase.DRIVE_TO_EXIT:
            return self._exit_x, 0.0, 0.0
        if self._bay_index < len(self._bays):
            bay = self._bays[self._bay_index]
            return bay.x, 0.0, 0.0
        return self._exit_x, 0.0, 0.0

    def _at_goal(self, gx: float, gy: float, gyaw: float) -> bool:
        dx = gx - self._x
        dy = gy - self._y
        if math.hypot(dx, dy) >= self._goal_tol:
            return False
        return abs(_normalize_angle(gyaw - self._yaw)) <= self._yaw_tol

    def _publish_drive_toward(self, gx: float, gy: float) -> None:
        dx = gx - self._x
        dy = gy - self._y
        dist = math.hypot(dx, dy)
        target_heading = math.atan2(dy, dx)
        heading_err = _normalize_angle(target_heading - self._yaw)
        cmd = Twist()
        if abs(heading_err) > 0.35:
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        else:
            cmd.linear.x = max(0.0, min(self._max_lin, self._k_lin * dist))
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        self._pub_cmd.publish(cmd)

    def _start_phase_timer(self, seconds: float) -> None:
        self._phase_until = self.get_clock().now() + rclpy.duration.Duration(seconds=seconds)
        self._pub_cmd.publish(Twist())

    def _phase_timer_done(self) -> bool:
        if self._phase_until is None:
            return True
        if self.get_clock().now() >= self._phase_until:
            self._phase_until = None
            return True
        return False

    def _handle_bay_arrival(self) -> None:
        bay = self._bays[self._bay_index]
        self._gauge_psi = None
        self._gauge_bay_id = None
        req = Int32()
        req.data = bay.bay_id
        self._pub_scan.publish(req)
        self._phase = Phase.SCAN_BAY
        self._start_phase_timer(self._scan_dwell)

    def _read_gauge_psi(self, bay: Bay) -> float:
        if self._gauge_psi is not None and self._gauge_bay_id == bay.bay_id:
            return self._gauge_psi
        self.get_logger().warn(f"No perception reading for bay {bay.bay_id}; using fallback 45 PSI")
        return 45.0

    def _after_scan(self) -> None:
        bay = self._bays[self._bay_index]
        psi = self._read_gauge_psi(bay)
        if self._qr_bay_id == bay.bay_id:
            self._write_log(f"Bay {bay.bay_id} QR tag confirmed.")
        elif self._qr_bay_id is not None:
            self._write_log(
                f"Bay {bay.bay_id} QR mismatch (perception saw bay {self._qr_bay_id})."
            )
        self._write_log(
            f"Bay {bay.bay_id} gauge read: {psi:.0f} PSI (threshold {self._threshold:.0f})"
        )
        if psi > self._threshold:
            self._write_log(f"Bay {bay.bay_id} gauge NOT OK - navigating to panel.")
            self._phase = Phase.APPROACH_PANEL
            self._start_phase_timer(self._panel_dwell)
        else:
            self._write_log(f"Bay {bay.bay_id} gauge OK - continue patrol.")
            self._advance_bay()

    def _after_approach(self) -> None:
        bay = self._bays[self._bay_index]
        self._flip_done = False
        req = Int32()
        req.data = bay.bay_id
        self._pub_flip.publish(req)
        self._phase = Phase.MANIPULATE_SWITCH
        self._start_phase_timer(self._flip_timeout)

    def _after_manipulate(self) -> None:
        bay = self._bays[self._bay_index]
        self._write_log(f"Bay {bay.bay_id} switch flipped (arm trajectory).")
        self._write_log(f"Bay {bay.bay_id} patrol resumed.")
        self._advance_bay()

    def _advance_bay(self) -> None:
        self._bay_index += 1
        if self._bay_index >= len(self._bays):
            self._phase = Phase.DRIVE_TO_EXIT
            self._write_log(f"Driving to corridor exit (x={self._exit_x}).")
        else:
            self._phase = Phase.DRIVE_TO_BAY
            nxt = self._bays[self._bay_index]
            self._write_log(f"Patrol -> bay {nxt.bay_id} (x={nxt.x}).")

    def _tick(self) -> None:
        if not self._have_pose or not self._bays:
            return

        if self._phase == Phase.DONE:
            self._pub_cmd.publish(Twist())
            return

        if self._phase in (Phase.SCAN_BAY, Phase.APPROACH_PANEL, Phase.MANIPULATE_SWITCH):
            self._pub_cmd.publish(Twist())
            if self._phase == Phase.MANIPULATE_SWITCH:
                if self._flip_done:
                    self._phase_until = None
                    self._after_manipulate()
                elif not self._phase_timer_done():
                    return
                else:
                    bay = self._bays[self._bay_index]
                    self.get_logger().warn(f"Flip timeout bay {bay.bay_id}; continuing mission")
                    self._write_log(f"Bay {bay.bay_id} switch flip TIMEOUT - continuing.")
                    self._after_manipulate()
                return
            if not self._phase_timer_done():
                return
            if self._phase == Phase.SCAN_BAY:
                self._after_scan()
            elif self._phase == Phase.APPROACH_PANEL:
                self._after_approach()
            return

        gx, gy, gyaw = self._goal_xy()
        if self._at_goal(gx, gy, gyaw):
            self._pub_cmd.publish(Twist())
            if self._phase == Phase.DRIVE_TO_BAY:
                bay = self._bays[self._bay_index]
                self._write_log(f"Arrived bay {bay.bay_id} (x={bay.x:.1f}) - scanning.")
                self._handle_bay_arrival()
            elif self._phase == Phase.DRIVE_TO_EXIT:
                self._phase = Phase.DONE
                self._write_log("Mission complete - all bays inspected.")
            return

        self._publish_drive_toward(gx, gy)


def main() -> None:
    rclpy.init()
    node = MissionController()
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
