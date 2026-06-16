"""Discovery mission: follow corridor spine to exit; stop on QR; inspect; register poses."""

from __future__ import annotations

from datetime import datetime, timezone
from enum import Enum, auto
from pathlib import Path
from typing import Optional, Set

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32, String

from inspection_robot.corridor_config import load_corridor
from inspection_robot.mission_types import normalize_angle, yaw_from_odom_q


class Phase(Enum):
    DRIVE_SPINE = auto()
    SCAN_BAY = auto()
    APPROACH_PANEL = auto()
    MANIPULATE_SWITCH = auto()
    RETREAT_TO_CENTER = auto()
    DONE = auto()


class DiscoveryController(Node):
    def __init__(self) -> None:
        super().__init__("discovery_controller")
        self.declare_parameter("corridor_file", "")
        self.declare_parameter("log_file", "")
        self.declare_parameter("max_linear", 0.2)
        self.declare_parameter("max_angular", 0.6)
        self.declare_parameter("k_linear", 0.8)
        self.declare_parameter("k_angular", 1.5)
        self.declare_parameter("scan_dwell_sec", 2.0)
        self.declare_parameter("flip_timeout_sec", 15.0)

        corridor_path = self.get_parameter("corridor_file").get_parameter_value().string_value
        log_path = self.get_parameter("log_file").get_parameter_value().string_value
        self._log_path = Path(log_path) if log_path else Path("logs/discovery.log")

        cfg = load_corridor(corridor_path)
        self._threshold = cfg.threshold_psi
        self._exit_x = cfg.exit_x
        self._layout = cfg.layout
        self._nav = self._layout.navigation

        self._max_lin = float(self.get_parameter("max_linear").value)
        self._max_ang = float(self.get_parameter("max_angular").value)
        self._k_lin = float(self.get_parameter("k_linear").value)
        self._k_ang = float(self.get_parameter("k_angular").value)
        self._scan_dwell = float(self.get_parameter("scan_dwell_sec").value)
        self._flip_timeout = float(self.get_parameter("flip_timeout_sec").value)

        self._phase = Phase.DRIVE_SPINE
        self._phase_until: Optional[rclpy.time.Time] = None
        self._maneuver_step = ""
        self._inspected: Set[int] = set()
        self._qr_offset = cfg.qr_registration_offset_x
        self._pending_bay: Optional[int] = None
        self._pending_stop_x: Optional[float] = None
        self._active_bay_id: Optional[int] = None
        self._stop_x: float = 0.0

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
        self._pub_active = self.create_publisher(Int32, "mission/active_bay", 10)
        self._pub_phase = self.create_publisher(String, "mission/bay_phase", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_subscription(Float32, "perception/gauge_psi", self._on_gauge_psi, 10)
        self.create_subscription(Int32, "perception/gauge_bay_id", self._on_gauge_bay, 10)
        self.create_subscription(Int32, "perception/qr_bay_id", self._on_qr_bay, 10)
        self.create_subscription(Bool, "manipulation/flip_done", self._on_flip_done, 10)
        self.create_timer(0.1, self._tick)

        self._log_path.parent.mkdir(parents=True, exist_ok=True)
        self._write_log(
            f"Discovery started - spine to exit x={self._exit_x:.1f}, QR-triggered stops."
        )

    def _timestamp(self) -> str:
        return datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    def _write_log(self, message: str) -> None:
        line = f"[{self._timestamp()}] {message}\n"
        with self._log_path.open("a", encoding="utf-8") as fh:
            fh.write(line)
        self.get_logger().info(message)
        print(message, flush=True)

    def _set_active_bay(self, bay_id: Optional[int], mode: str = "") -> None:
        active = Int32()
        active.data = int(bay_id) if bay_id is not None else -1
        self._pub_active.publish(active)
        phase = String()
        phase.data = mode if bay_id is not None else ""
        self._pub_phase.publish(phase)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._x = float(p.x)
        self._y = float(p.y)
        self._yaw = yaw_from_odom_q(q.w, q.x, q.y, q.z)
        self._have_pose = True

    def _on_gauge_psi(self, msg: Float32) -> None:
        self._gauge_psi = float(msg.data)

    def _on_gauge_bay(self, msg: Int32) -> None:
        self._gauge_bay_id = int(msg.data)

    def _on_qr_bay(self, msg: Int32) -> None:
        bay_id = int(msg.data)
        self._qr_bay_id = bay_id
        if self._phase == Phase.DRIVE_SPINE and bay_id not in self._inspected:
            self._pending_bay = bay_id
            self._pending_stop_x = self._x + self._qr_offset

    def _on_flip_done(self, msg: Bool) -> None:
        if msg.data:
            self._flip_done = True

    def _at_position(self, gx: float, gy: float, tol: float | None = None) -> bool:
        limit = self._nav.goal_tolerance if tol is None else tol
        return abs(gx - self._x) <= limit and abs(gy - self._y) <= limit

    def _at_yaw(self, gyaw: float, tol: float | None = None) -> bool:
        limit = self._nav.yaw_tolerance if tol is None else tol
        return abs(normalize_angle(gyaw - self._yaw)) <= limit

    def _publish_rotate_to(self, gyaw: float) -> None:
        heading_err = normalize_angle(gyaw - self._yaw)
        cmd = Twist()
        if abs(heading_err) > self._nav.rotate_stop_rad:
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        self._pub_cmd.publish(cmd)

    def _publish_drive_toward(self, gx: float, gy: float) -> None:
        import math

        dx = gx - self._x
        dy = gy - self._y
        dist = math.hypot(dx, dy)
        heading_err = normalize_angle(math.atan2(dy, dx) - self._yaw)
        cmd = Twist()
        if abs(heading_err) > self._nav.turn_threshold_rad:
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        else:
            cmd.linear.x = max(0.0, min(self._max_lin, self._k_lin * dist))
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        self._pub_cmd.publish(cmd)

    def _publish_spine_toward_x(self, target_x: float) -> None:
        """Drive along corridor centerline toward target_x."""
        py = self._layout.patrol_y
        pyaw = self._layout.patrol_yaw
        if abs(self._y - py) > self._nav.lineup_tolerance:
            self._publish_drive_toward(self._x + 0.5, py)
            return
        if not self._at_yaw(pyaw, self._nav.yaw_tolerance):
            self._publish_rotate_to(pyaw)
            return
        self._publish_drive_toward(target_x, py)

    def _publish_spine_toward_exit(self) -> None:
        self._publish_spine_toward_x(self._exit_x)

    def _publish_corridor_lineup(self, gx: float, py: float, pyaw: float) -> None:
        lineup = self._nav.lineup_tolerance
        if abs(self._y - py) > lineup or not self._at_yaw(pyaw, self._nav.yaw_tolerance):
            self._publish_drive_toward(gx, py)
            return
        dx = gx - self._x
        if abs(dx) <= lineup:
            self._pub_cmd.publish(Twist())
            return
        if not self._at_yaw(pyaw, self._nav.yaw_tolerance):
            self._publish_rotate_to(pyaw)
            return
        cmd = Twist()
        cmd.linear.x = max(-self._max_lin, min(self._max_lin, self._k_lin * dx))
        self._pub_cmd.publish(cmd)

    def _publish_lateral_at_yaw(self, target_y: float, gyaw: float) -> None:
        if not self._at_yaw(gyaw, self._nav.panel_yaw_tolerance):
            self._publish_rotate_to(gyaw)
            return
        along = (target_y - self._y) * __import__("math").sin(gyaw)
        if abs(along) <= self._nav.drive_stop_m:
            self._pub_cmd.publish(Twist())
            return
        cmd = Twist()
        cmd.linear.x = max(-self._max_lin, min(self._max_lin, self._k_lin * along))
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

    def _begin_inspect(self, bay_id: int) -> None:
        self._active_bay_id = bay_id
        self._stop_x = self._x
        self._gauge_psi = None
        self._gauge_bay_id = None
        self._pending_bay = None
        self._pending_stop_x = None
        req = Int32()
        req.data = bay_id
        self._pub_scan.publish(req)
        self._set_active_bay(bay_id, "scan")
        self._phase = Phase.SCAN_BAY
        self._start_phase_timer(self._scan_dwell)
        self._write_log(f"QR bay {bay_id} at x={self._stop_x:.2f} - scanning.")

    def _read_gauge_psi(self, bay_id: int) -> float:
        if self._gauge_psi is not None and self._gauge_bay_id == bay_id:
            return self._gauge_psi
        self.get_logger().warn(f"No gauge reading for bay {bay_id}; fallback 45 PSI")
        return 45.0

    def _after_scan(self) -> None:
        bay_id = self._active_bay_id
        if bay_id is None:
            return
        psi = self._read_gauge_psi(bay_id)
        if self._qr_bay_id == bay_id:
            self._write_log(f"Bay {bay_id} QR confirmed.")
        self._write_log(
            f"Bay {bay_id} gauge read: {psi:.0f} PSI (threshold {self._threshold:.0f})"
        )
        if psi > self._threshold:
            self._write_log(f"Bay {bay_id} NOT OK - panel approach.")
            self._phase = Phase.APPROACH_PANEL
            self._maneuver_step = "lineup"
            self._set_active_bay(bay_id, "approach")
        else:
            self._write_log(f"Bay {bay_id} OK - resume spine.")
            self._finish_bay()

    def _after_approach(self) -> None:
        bay_id = self._active_bay_id
        if bay_id is None:
            return
        self._write_log(f"Bay {bay_id} at panel - flipping switch.")
        self._flip_done = False
        req = Int32()
        req.data = bay_id
        self._pub_flip.publish(req)
        self._set_active_bay(bay_id, "flip")
        self._phase = Phase.MANIPULATE_SWITCH
        self._start_phase_timer(self._flip_timeout)

    def _after_manipulate(self) -> None:
        bay_id = self._active_bay_id
        if bay_id is None:
            return
        self._write_log(f"Bay {bay_id} switch flipped - rejoin spine.")
        self._phase = Phase.RETREAT_TO_CENTER
        self._maneuver_step = "backout"
        self._set_active_bay(bay_id, "retreat")

    def _finish_bay(self) -> None:
        if self._active_bay_id is not None:
            self._inspected.add(self._active_bay_id)
        self._active_bay_id = None
        self._set_active_bay(None, "")
        self._phase = Phase.DRIVE_SPINE
        self._write_log(
            f"Resume spine toward exit ({len(self._inspected)} bays inspected)."
        )

    def _tick_approach_panel(self) -> None:
        lineup_x = self._stop_x
        patrol_y = self._layout.patrol_y
        patrol_yaw = self._layout.patrol_yaw
        gy = self._layout.approach_y
        gyaw = self._layout.approach_yaw
        lineup = self._nav.lineup_tolerance

        if self._maneuver_step == "lineup":
            lined_up = (
                abs(self._x - lineup_x) <= lineup
                and abs(self._y - patrol_y) <= lineup
                and self._at_yaw(patrol_yaw, self._nav.yaw_tolerance)
            )
            if lined_up:
                self._maneuver_step = "turn"
            else:
                self._publish_corridor_lineup(lineup_x, patrol_y, patrol_yaw)
            return
        if self._maneuver_step == "turn":
            if self._at_yaw(gyaw, self._nav.panel_yaw_tolerance):
                self._maneuver_step = "sidestep"
            else:
                self._publish_rotate_to(gyaw)
            return
        if self._maneuver_step == "sidestep":
            if abs(self._y - gy) <= self._nav.panel_position_tolerance:
                self._maneuver_step = "final"
            else:
                self._publish_lateral_at_yaw(gy, gyaw)
            return
        if self._at_yaw(gyaw, self._nav.panel_yaw_tolerance):
            self._pub_cmd.publish(Twist())
            self._after_approach()
        else:
            self._publish_rotate_to(gyaw)

    def _tick_retreat_center(self) -> None:
        patrol_y = self._layout.patrol_y
        patrol_yaw = self._layout.patrol_yaw
        approach_yaw = self._layout.approach_yaw
        lineup = self._nav.lineup_tolerance

        if self._maneuver_step == "backout":
            if abs(self._y - patrol_y) <= self._nav.panel_position_tolerance:
                self._maneuver_step = "turn"
            else:
                self._publish_lateral_at_yaw(patrol_y, approach_yaw)
            return
        if self._maneuver_step == "turn":
            if self._at_yaw(patrol_yaw, self._nav.panel_yaw_tolerance):
                self._maneuver_step = "lineup"
            else:
                self._publish_rotate_to(patrol_yaw)
            return
        if self._maneuver_step == "lineup":
            lined_up = abs(self._x - self._stop_x) <= lineup and self._at_yaw(
                patrol_yaw, self._nav.yaw_tolerance
            )
            if lined_up:
                self._pub_cmd.publish(Twist())
                self._finish_bay()
            else:
                self._publish_corridor_lineup(self._stop_x, patrol_y, patrol_yaw)
            return

    def _tick(self) -> None:
        if not self._have_pose:
            return

        if self._phase == Phase.DONE:
            self._pub_cmd.publish(Twist())
            return

        if self._phase in (Phase.SCAN_BAY, Phase.MANIPULATE_SWITCH):
            self._pub_cmd.publish(Twist())
            if self._phase == Phase.MANIPULATE_SWITCH:
                if self._flip_done:
                    self._phase_until = None
                    self._after_manipulate()
                elif not self._phase_timer_done():
                    return
                else:
                    self.get_logger().warn("Flip timeout; continuing.")
                    self._after_manipulate()
                return
            if not self._phase_timer_done():
                return
            if self._phase == Phase.SCAN_BAY:
                self._after_scan()
            return

        if self._phase == Phase.APPROACH_PANEL:
            self._tick_approach_panel()
            return
        if self._phase == Phase.RETREAT_TO_CENTER:
            self._tick_retreat_center()
            return

        if self._phase == Phase.DRIVE_SPINE:
            if self._pending_bay is not None and self._pending_stop_x is not None:
                if self._x >= self._pending_stop_x - self._nav.goal_tolerance:
                    self._pub_cmd.publish(Twist())
                    self._begin_inspect(self._pending_bay)
                else:
                    self._publish_spine_toward_x(self._pending_stop_x)
                return
            if self._x >= self._exit_x - self._nav.goal_tolerance:
                self._phase = Phase.DONE
                self._set_active_bay(None, "")
                self._write_log(
                    f"Discovery complete - {len(self._inspected)} bays inspected at exit."
                )
                self._pub_cmd.publish(Twist())
                return
            self._publish_spine_toward_exit()


def main() -> None:
    rclpy.init()
    node = DiscoveryController()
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
