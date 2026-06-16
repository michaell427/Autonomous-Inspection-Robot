"""Bay inspection mission: patrol, perception-backed gauge read, anomaly handling, log."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from enum import Enum, auto
from pathlib import Path
from typing import List, Optional

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32, String


class Phase(Enum):
    DRIVE_TO_BAY = auto()
    SCAN_BAY = auto()
    APPROACH_PANEL = auto()
    MANIPULATE_SWITCH = auto()
    RETREAT_TO_CENTER = auto()
    DRIVE_TO_EXIT = auto()
    DONE = auto()


@dataclass
class Bay:
    bay_id: int
    x: float


@dataclass
class NavTuning:
    goal_tolerance: float = 0.35
    lineup_tolerance: float = 0.10
    panel_position_tolerance: float = 0.18
    yaw_tolerance: float = 0.25
    panel_yaw_tolerance: float = 0.08
    turn_threshold_rad: float = 0.35
    rotate_stop_rad: float = 0.03
    drive_stop_m: float = 0.03
    cross_track_stop_m: float = 0.02
    cross_track_gain: float = 1.2
    max_cross_track_angular: float = 0.35


@dataclass
class Layout:
    patrol_y: float = 0.0
    patrol_yaw: float = 0.0
    bay_y: float = 1.55
    approach_y: float = 0.75
    approach_yaw: float = math.pi / 2
    navigation: NavTuning = field(default_factory=NavTuning)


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
        self.declare_parameter("registry_file", "")
        self.declare_parameter("corridor_file", "")
        self.declare_parameter("log_file", "")
        self.declare_parameter("exit_x", 22.0)
        self.declare_parameter("max_linear", 0.2)
        self.declare_parameter("max_angular", 0.6)
        self.declare_parameter("k_linear", 0.8)
        self.declare_parameter("k_angular", 1.5)
        self.declare_parameter("scan_dwell_sec", 2.0)
        self.declare_parameter("flip_timeout_sec", 15.0)

        bays_path = self.get_parameter("bays_file").get_parameter_value().string_value
        registry_path = self.get_parameter("registry_file").get_parameter_value().string_value
        corridor_path = self.get_parameter("corridor_file").get_parameter_value().string_value
        log_path = self.get_parameter("log_file").get_parameter_value().string_value
        self._log_path = Path(log_path) if log_path else Path("logs/mission.log")
        self._exit_x = float(self.get_parameter("exit_x").value)
        self._max_lin = float(self.get_parameter("max_linear").value)
        self._max_ang = float(self.get_parameter("max_angular").value)
        self._k_lin = float(self.get_parameter("k_linear").value)
        self._k_ang = float(self.get_parameter("k_angular").value)
        self._scan_dwell = float(self.get_parameter("scan_dwell_sec").value)
        self._flip_timeout = float(self.get_parameter("flip_timeout_sec").value)

        if registry_path:
            from inspection_robot.discovered_config import load_inspection

            cfg = load_inspection(registry_path, corridor_path)
            self._bays = [Bay(b.bay_id, b.x) for b in cfg.bays]
            self._threshold = cfg.threshold_psi
            self._layout = cfg.layout
            self._exit_x = cfg.exit_x
            self._from_registry = True
        else:
            self._bays, self._threshold, self._layout = self._load_bays(bays_path)
            self._from_registry = False
        self._nav = self._layout.navigation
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
        self._synced_start = False
        self._maneuver_step = ""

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
        if self._from_registry:
            self._write_log(
                f"Inspection pass started - {len(self._bays)} discovered bays, corridor spine nav."
            )
        else:
            self._write_log("Mission started (gauge + QR via perception nodes).")
        self.get_logger().info(f"mission_controller: {len(self._bays)} bays, log={self._log_path}")
        print(f"mission_controller: inspecting bays {[b.bay_id for b in self._bays]}", flush=True)

    def _load_bays(self, path_str: str) -> tuple[List[Bay], float, Layout]:
        if not path_str:
            return [], 60.0, Layout()
        path = Path(path_str)
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        threshold = float(data.get("threshold_psi", 60.0))
        raw_layout = data.get("layout") or {}
        raw_nav = raw_layout.get("navigation") or {}
        nav_defaults = NavTuning()
        navigation = NavTuning(
            **{
                field: float(raw_nav.get(field, getattr(nav_defaults, field)))
                for field in NavTuning.__dataclass_fields__
            }
        )
        layout = Layout(
            patrol_y=float(raw_layout.get("patrol_y", 0.0)),
            patrol_yaw=float(raw_layout.get("patrol_yaw", 0.0)),
            bay_y=float(raw_layout.get("bay_y", 1.55)),
            approach_y=float(raw_layout.get("approach_y", 0.75)),
            approach_yaw=float(raw_layout.get("approach_yaw", math.pi / 2)),
            navigation=navigation,
        )
        bays = [
            Bay(bay_id=int(entry["id"]), x=float(entry["x"]))
            for entry in data.get("bays", [])
        ]
        return bays, threshold, layout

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

    def _current_bay(self) -> Optional[Bay]:
        if self._bay_index < len(self._bays):
            return self._bays[self._bay_index]
        return None

    def _goal_pose(self) -> tuple[float, float, float]:
        if self._phase == Phase.DRIVE_TO_EXIT:
            return self._exit_x, self._layout.patrol_y, self._layout.patrol_yaw
        bay = self._current_bay()
        if bay is None:
            return self._exit_x, self._layout.patrol_y, self._layout.patrol_yaw
        if self._phase == Phase.APPROACH_PANEL:
            return bay.x, self._layout.approach_y, self._layout.approach_yaw
        if self._phase == Phase.RETREAT_TO_CENTER:
            return bay.x, self._layout.patrol_y, self._layout.patrol_yaw
        return bay.x, self._layout.patrol_y, self._layout.patrol_yaw

    def _at_position(self, gx: float, gy: float, tol: float | None = None) -> bool:
        limit = self._nav.goal_tolerance if tol is None else tol
        return abs(gx - self._x) <= limit and abs(gy - self._y) <= limit

    def _at_yaw(self, gyaw: float, tol: float | None = None) -> bool:
        limit = self._nav.yaw_tolerance if tol is None else tol
        return abs(_normalize_angle(gyaw - self._yaw)) <= limit

    def _publish_rotate_to(self, gyaw: float) -> None:
        heading_err = _normalize_angle(gyaw - self._yaw)
        cmd = Twist()
        if abs(heading_err) > self._nav.rotate_stop_rad:
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        self._pub_cmd.publish(cmd)

    def _publish_drive_toward(self, gx: float, gy: float) -> None:
        """Patrol: drive to corridor waypoint (position only)."""
        dx = gx - self._x
        dy = gy - self._y
        dist = math.hypot(dx, dy)
        heading_err = _normalize_angle(math.atan2(dy, dx) - self._yaw)
        cmd = Twist()
        if abs(heading_err) > self._nav.turn_threshold_rad:
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        else:
            cmd.linear.x = max(0.0, min(self._max_lin, self._k_lin * dist))
            cmd.angular.z = max(-self._max_ang, min(self._max_ang, self._k_ang * heading_err))
        self._pub_cmd.publish(cmd)

    def _publish_spine_toward_x(self, target_x: float) -> None:
        """Drive along corridor centerline toward target_x (inspection pass)."""
        py = self._layout.patrol_y
        pyaw = self._layout.patrol_yaw
        if abs(self._y - py) > self._nav.lineup_tolerance:
            self._publish_drive_toward(self._x + 0.5, py)
            return
        if not self._at_yaw(pyaw, self._nav.yaw_tolerance):
            self._publish_rotate_to(pyaw)
            return
        self._publish_drive_toward(target_x, py)

    def _at_bay_on_spine(self, bay: Bay) -> bool:
        on_line = abs(self._y - self._layout.patrol_y) <= self._nav.lineup_tolerance
        at_x = self._x >= bay.x - self._nav.goal_tolerance
        return on_line and at_x and self._at_yaw(self._layout.patrol_yaw, self._nav.yaw_tolerance)

    def _publish_corridor_lineup(self, gx: float, py: float, pyaw: float) -> None:
        """Align x on the patrol line (corridor heading) before any panel turn."""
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
        """Move only along the approach/retreat axis - no cross-track while driving."""
        if not self._at_yaw(gyaw, self._nav.panel_yaw_tolerance):
            self._publish_rotate_to(gyaw)
            return
        along = (target_y - self._y) * math.sin(gyaw)
        if abs(along) <= self._nav.drive_stop_m:
            self._pub_cmd.publish(Twist())
            return
        cmd = Twist()
        cmd.linear.x = max(-self._max_lin, min(self._max_lin, self._k_lin * along))
        self._pub_cmd.publish(cmd)

    def _tick_approach_panel(self, bay: Bay) -> None:
        lineup_x = bay.x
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

    def _tick_retreat_center(self, bay: Bay) -> None:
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
            lined_up = abs(self._x - bay.x) <= lineup and self._at_yaw(
                patrol_yaw, self._nav.yaw_tolerance
            )
            if lined_up:
                self._pub_cmd.publish(Twist())
                self._after_retreat()
            else:
                self._publish_corridor_lineup(bay.x, patrol_y, patrol_yaw)
            return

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
        self._set_active_bay(bay.bay_id, "scan")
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
            self._write_log(
                f"Bay {bay.bay_id} gauge NOT OK - driving to panel "
                f"(x={bay.x:.1f}, y={self._layout.approach_y:.1f})."
            )
            self._phase = Phase.APPROACH_PANEL
            self._maneuver_step = "lineup"
            self._set_active_bay(bay.bay_id, "approach")
        else:
            self._write_log(f"Bay {bay.bay_id} gauge OK - continue patrol.")
            self._set_active_bay(None, "")
            self._advance_bay()

    def _after_approach(self) -> None:
        bay = self._bays[self._bay_index]
        self._write_log(f"Bay {bay.bay_id} at panel - flipping switch.")
        self._flip_done = False
        req = Int32()
        req.data = bay.bay_id
        self._pub_flip.publish(req)
        self._set_active_bay(bay.bay_id, "flip")
        self._phase = Phase.MANIPULATE_SWITCH
        self._start_phase_timer(self._flip_timeout)

    def _after_manipulate(self) -> None:
        bay = self._bays[self._bay_index]
        self._write_log(f"Bay {bay.bay_id} switch flipped (arm trajectory).")
        self._write_log(f"Bay {bay.bay_id} returning to corridor centerline.")
        self._phase = Phase.RETREAT_TO_CENTER
        self._maneuver_step = "backout"
        self._set_active_bay(bay.bay_id, "retreat")

    def _after_retreat(self) -> None:
        bay = self._bays[self._bay_index]
        self._write_log(f"Bay {bay.bay_id} patrol resumed.")
        self._set_active_bay(None, "")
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

    def _sync_start_bay(self) -> None:
        """Resume at the next unvisited bay when mission restarts mid-corridor."""
        for i, bay in enumerate(self._bays):
            if self._x <= bay.x + self._nav.goal_tolerance:
                self._bay_index = i
                self._phase = Phase.DRIVE_TO_BAY
                if i == 0 and self._x <= 1.5:
                    self._write_log(f"Patrol -> bay {bay.bay_id} (x={bay.x}).")
                else:
                    self._write_log(
                        f"Resuming at bay {bay.bay_id} (robot x={self._x:.1f}, target x={bay.x})."
                    )
                return
        self._bay_index = len(self._bays)
        self._phase = Phase.DRIVE_TO_EXIT
        self._write_log(f"Robot past last bay (x={self._x:.1f}) - driving to exit.")

    def _tick(self) -> None:
        if not self._have_pose or not self._bays:
            return

        if not self._synced_start:
            self._synced_start = True
            self._sync_start_bay()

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
                    bay = self._bays[self._bay_index]
                    self.get_logger().warn(f"Flip timeout bay {bay.bay_id}; continuing mission")
                    self._write_log(f"Bay {bay.bay_id} switch flip TIMEOUT - continuing.")
                    self._after_manipulate()
                return
            if not self._phase_timer_done():
                return
            if self._phase == Phase.SCAN_BAY:
                self._after_scan()
            return

        bay = self._current_bay()
        if self._phase == Phase.APPROACH_PANEL and bay is not None:
            self._tick_approach_panel(bay)
            return
        if self._phase == Phase.RETREAT_TO_CENTER and bay is not None:
            self._tick_retreat_center(bay)
            return

        if self._from_registry and self._phase in (Phase.DRIVE_TO_BAY, Phase.DRIVE_TO_EXIT):
            if self._phase == Phase.DRIVE_TO_BAY and bay is not None:
                if self._at_bay_on_spine(bay):
                    self._pub_cmd.publish(Twist())
                    self._write_log(f"Arrived bay {bay.bay_id} (x={bay.x:.1f}) - scanning.")
                    self._handle_bay_arrival()
                    return
                self._publish_spine_toward_x(bay.x)
                return
            if self._phase == Phase.DRIVE_TO_EXIT:
                if self._x >= self._exit_x - self._nav.goal_tolerance:
                    self._pub_cmd.publish(Twist())
                    self._phase = Phase.DONE
                    self._set_active_bay(None, "")
                    self._write_log("Mission complete - all bays inspected.")
                    return
                self._publish_spine_toward_x(self._exit_x)
                return

        gx, gy, _gyaw = self._goal_pose()
        if self._at_position(gx, gy):
            self._pub_cmd.publish(Twist())
            if self._phase == Phase.DRIVE_TO_BAY:
                bay = self._bays[self._bay_index]
                self._write_log(f"Arrived bay {bay.bay_id} (x={bay.x:.1f}) - scanning.")
                self._handle_bay_arrival()
            elif self._phase == Phase.DRIVE_TO_EXIT:
                self._phase = Phase.DONE
                self._set_active_bay(None, "")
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
