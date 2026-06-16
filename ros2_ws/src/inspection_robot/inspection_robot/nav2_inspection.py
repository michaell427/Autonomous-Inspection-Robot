"""Nav2 inspection: plan on saved map, visit discovered bays, scan + panel fix."""

from __future__ import annotations

import math
import time
from datetime import datetime, timezone
from enum import Enum, auto
from pathlib import Path
from typing import Optional, Set

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32, String

from inspection_robot.discovered_config import load_inspection
from inspection_robot.mission_types import Layout, normalize_angle, yaw_from_odom_q


class Phase(Enum):
    NAV_TO_BAY = auto()
    SCAN_BAY = auto()
    NAV_TO_PANEL = auto()
    APPROACH_PANEL = auto()
    MANIPULATE_SWITCH = auto()
    RETREAT_TO_CENTER = auto()
    NAV_TO_SPINE = auto()
    NAV_TO_EXIT = auto()
    DONE = auto()


class Nav2Inspection(Node):
    def __init__(self) -> None:
        super().__init__("nav2_inspection")
        self.declare_parameter("registry_file", "")
        self.declare_parameter("corridor_file", "")
        self.declare_parameter("log_file", "")
        self.declare_parameter("scan_dwell_sec", 2.0)
        self.declare_parameter("flip_timeout_sec", 15.0)
        self.declare_parameter("nav2_wait_sec", 120.0)

        registry = self.get_parameter("registry_file").get_parameter_value().string_value
        corridor = self.get_parameter("corridor_file").get_parameter_value().string_value
        log_path = self.get_parameter("log_file").get_parameter_value().string_value
        self._log_path = Path(log_path) if log_path else Path("logs/nav2_inspection.log")

        cfg = load_inspection(registry, corridor)
        self._bays = cfg.bays
        self._threshold = cfg.threshold_psi
        self._exit_x = cfg.exit_x
        self._layout: Layout = cfg.layout
        self._nav = self._layout.navigation
        self._scan_dwell = float(self.get_parameter("scan_dwell_sec").value)
        self._flip_timeout = float(self.get_parameter("flip_timeout_sec").value)
        self._nav2_wait = float(self.get_parameter("nav2_wait_sec").value)

        self._navigator = BasicNavigator()
        self._bay_index = 0
        self._scanned: Set[int] = set()
        self._inspected: Set[int] = set()
        self._pending_fix: list[int] = []
        self._phase = Phase.NAV_TO_BAY
        self._phase_until: Optional[rclpy.time.Time] = None
        self._maneuver_step = ""
        self._maneuver_step_since = 0.0
        self._stop_x = 0.0

        self._x = 1.0
        self._y = 0.0
        self._yaw = 0.0
        self._gauge_psi: Optional[float] = None
        self._gauge_bay_id: Optional[int] = None
        self._qr_bay_id: Optional[int] = None
        self._flip_done = False
        self._nav_pending = False
        self._nav_failures = 0
        self._nav_started_at: Optional[float] = None
        self._nav_timeout = 30.0
        self._fix_after_nav = False
        self._started = False
        self._nav2_ready = False

        self._pub_cmd = self.create_publisher(TwistStamped, "mission/cmd_vel", 10)
        self._pub_scan = self.create_publisher(Int32, "perception/scan_bay", 10)
        self._pub_flip = self.create_publisher(Int32, "manipulation/flip_switch", 10)
        self._pub_active = self.create_publisher(Int32, "mission/active_bay", 10)
        self._pub_phase = self.create_publisher(String, "mission/bay_phase", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_subscription(Float32, "perception/gauge_psi", self._on_gauge_psi, 10)
        self.create_subscription(Int32, "perception/gauge_bay_id", self._on_gauge_bay, 10)
        self.create_subscription(Int32, "perception/qr_bay_id", self._on_qr_bay, 10)
        self.create_subscription(Bool, "manipulation/flip_done", self._on_flip_done, 10)

        self._log_path.parent.mkdir(parents=True, exist_ok=True)
        self._write_log(
            f"Nav2 inspection started - {len(self._bays)} bays from registry (map planner)."
        )

    def _timestamp(self) -> str:
        return datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    def _write_log(self, message: str) -> None:
        line = f"[{self._timestamp()}] {message}\n"
        with self._log_path.open("a", encoding="utf-8") as fh:
            fh.write(line)
        self.get_logger().info(message)
        print(message, flush=True)

    def _publish_cmd(self, twist: Twist | None = None) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist = twist if twist is not None else Twist()
        self._pub_cmd.publish(msg)

    def _stop_cmd(self) -> None:
        self._publish_cmd(Twist())

    def _finish_mission(self, message: str = "Nav2 inspection complete - stopped.") -> None:
        if self._phase == Phase.DONE:
            return
        self._phase = Phase.DONE
        self._nav_pending = False
        try:
            self._navigator.cancelTask()
        except Exception as exc:
            self.get_logger().warn(f"cancelTask: {exc}")
        self._stop_cmd()
        self._set_active_bay(None, "")
        self._write_log(message)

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
        q = msg.pose.pose.orientation
        self._yaw = yaw_from_odom_q(q.w, q.x, q.y, q.z)

    def _on_gauge_psi(self, msg: Float32) -> None:
        self._gauge_psi = float(msg.data)

    def _on_gauge_bay(self, msg: Int32) -> None:
        self._gauge_bay_id = int(msg.data)

    def _on_qr_bay(self, msg: Int32) -> None:
        self._qr_bay_id = int(msg.data)

    def _on_flip_done(self, msg: Bool) -> None:
        if msg.data:
            self._flip_done = True

    def _current_bay(self):
        if self._bay_index < len(self._bays):
            return self._bays[self._bay_index]
        return None

    def _approach_goal(self, bay) -> tuple[float, float, float]:
        """Nav2 stops on the mapped spine; local turn + sidestep reach the switch."""
        return bay.x, self._layout.patrol_y, self._layout.patrol_yaw

    def _panel_goal(self, bay) -> tuple[float, float, float]:
        px = bay.x + self._layout.switch_offset_x
        py = self._layout.panel_approach_y
        return px, py, self._layout.approach_yaw

    def _at_panel_pose(self, bay, relaxed: bool = False) -> bool:
        px, py, pyaw = self._panel_goal(bay)
        pos_tol = 0.15 if relaxed else self._nav.panel_position_tolerance
        yaw_tol = 0.12 if relaxed else self._nav.panel_yaw_tolerance
        return (
            abs(self._x - px) <= pos_tol
            and abs(self._y - py) <= pos_tol
            and self._at_yaw(pyaw, yaw_tol)
        )

    def _set_maneuver_step(self, step: str) -> None:
        if step != self._maneuver_step:
            self._maneuver_step = step
            self._maneuver_step_since = time.monotonic()

    def _maneuver_stuck(self, limit_sec: float = 12.0) -> bool:
        return time.monotonic() - self._maneuver_step_since > limit_sec

    def _next_unscanned_index(self) -> Optional[int]:
        for i, bay in enumerate(self._bays):
            if bay.bay_id not in self._scanned:
                return i
        return None

    def _set_bay_index_for_id(self, bay_id: int) -> bool:
        for i, bay in enumerate(self._bays):
            if bay.bay_id == bay_id:
                self._bay_index = i
                return True
        return False

    def _goto_next_work(self) -> None:
        next_idx = self._next_unscanned_index()
        if next_idx is not None:
            self._bay_index = next_idx
            self._phase = Phase.NAV_TO_BAY
            self._begin_nav_to_bay()
            return
        self._finish_mission(
            f"All {len(self._inspected)} bays inspected - stopped."
        )

    def _begin_fix_bay(self, bay_id: int) -> None:
        if not self._set_bay_index_for_id(bay_id):
            self.get_logger().error(f"Unknown bay id {bay_id} for panel fix.")
            self._goto_next_work()
            return
        bay = self._current_bay()
        if bay is None:
            self._goto_next_work()
            return
        self._stop_x = bay.x
        self._fix_after_nav = True
        self._phase = Phase.NAV_TO_BAY
        self._set_active_bay(bay_id, "approach")
        self._write_log(
            f"Bay {bay_id} panel fix - Nav2 return to spine (x={bay.x:.2f}), "
            f"then turn + sidestep."
        )
        self._begin_nav_to_bay()

    def _complete_bay_fix(self) -> None:
        bay = self._current_bay()
        if bay is not None:
            self._inspected.add(bay.bay_id)
            self._write_log(
                f"Bay {bay.bay_id} fix complete "
                f"({len(self._inspected)}/{len(self._bays)} bays done)."
            )
        self._set_active_bay(None, "")
        self._goto_next_work()

    def _cancel_nav(self) -> None:
        self._nav_pending = False
        self._nav_started_at = None
        try:
            self._navigator.cancelTask()
        except Exception as exc:
            self.get_logger().warn(f"cancelTask: {exc}")
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            self._spin_both(0.05)

    def _begin_local_panel_approach(self, bay) -> None:
        self._cancel_nav()
        self._stop_cmd()
        self._phase = Phase.APPROACH_PANEL
        self._set_active_bay(bay.bay_id, "approach")
        if self._at_panel_pose(bay):
            self._begin_flip(bay)
        else:
            self._set_maneuver_step("lineup")
            self._write_log(
                f"Bay {bay.bay_id} lineup on spine "
                f"(x={self._x:.2f}, y={self._y:.2f}, target x={bay.x:.2f})."
            )

    def _begin_flip(self, bay) -> None:
        if not self._at_panel_pose(bay, relaxed=True):
            self.get_logger().warn(
                f"Bay {bay.bay_id} not at panel pose yet; arm hold."
            )
            return
        self._stop_cmd()
        self._flip_done = False
        req = Int32()
        req.data = bay.bay_id
        self._pub_flip.publish(req)
        self._set_active_bay(bay.bay_id, "flip")
        self._phase = Phase.MANIPULATE_SWITCH
        self._start_phase_timer(self._flip_timeout)
        self._write_log(
            f"Bay {bay.bay_id} at switch (x={self._x:.2f}, y={self._y:.2f}) - flipping."
        )

    def _pose_on_map(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _spin_both(self, timeout_sec: float = 0.0) -> None:
        rclpy.spin_once(self, timeout_sec=timeout_sec)
        rclpy.spin_once(self._navigator, timeout_sec=timeout_sec)

    def _wait_for_active(self, node: str) -> bool:
        client = self.create_client(GetState, f"/{node}/get_state")
        deadline = time.monotonic() + self._nav2_wait
        while time.monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=0.5):
                self._spin_both(0.1)
                continue
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if future.done() and future.result() is not None:
                if future.result().current_state.label == "active":
                    self.get_logger().info(f"/{node} is active")
                    return True
            self._spin_both(0.5)
        self.get_logger().error(f"Timed out waiting for /{node} to become active")
        return False

    def _wait_nav2(self) -> bool:
        # Do not use BasicNavigator.waitUntilNav2Active() on Windows: it races the
        # lifecycle activator and can hang forever waiting for amcl_pose.
        self._navigator.initial_pose = self._pose_on_map(
            self._x, self._y, self._layout.patrol_yaw
        )
        self.get_logger().info("Waiting for Nav2 (AMCL + bt_navigator active)...")
        for node in ("amcl", "bt_navigator"):
            if not self._wait_for_active(node):
                return False

        self._navigator._setInitialPose()
        pose_deadline = time.monotonic() + 15.0
        while (
            not self._navigator.initial_pose_received
            and time.monotonic() < pose_deadline
        ):
            self._spin_both(0.2)
        if not self._navigator.initial_pose_received:
            self.get_logger().warn(
                "No /amcl_pose yet; continuing (AMCL uses set_initial_pose from params)."
            )
        self.get_logger().info("Nav2 is ready for use!")
        self._nav2_ready = True
        return True

    def start_mission(self) -> None:
        self.create_timer(0.2, self._tick)

    def _send_nav_goal(self, x: float, y: float, yaw: float) -> None:
        self._cancel_nav()
        self._navigator.goToPose(self._pose_on_map(x, y, yaw))
        self._nav_pending = True
        self._nav_started_at = time.monotonic()

    def _poll_nav(self) -> Optional[bool]:
        if not self._nav_pending:
            return None
        if (
            self._nav_started_at is not None
            and time.monotonic() - self._nav_started_at > self._nav_timeout
        ):
            self.get_logger().warn("Nav2 goal timed out.")
            self._nav_pending = False
            self._nav_started_at = None
            return False
        if not self._navigator.isTaskComplete():
            return None
        self._nav_pending = False
        self._nav_started_at = None
        result = self._navigator.getResult()
        return result == TaskResult.SUCCEEDED

    def _update_pose_from_tf(self) -> None:
        if self._phase in (Phase.APPROACH_PANEL, Phase.RETREAT_TO_CENTER):
            return
        try:
            tf = self._navigator.getTfBuffer().lookup_transform(
                "map", "base_footprint", rclpy.time.Time()
            )
            self._x = float(tf.transform.translation.x)
            self._y = float(tf.transform.translation.y)
            q = tf.transform.rotation
            self._yaw = yaw_from_odom_q(q.w, q.x, q.y, q.z)
        except Exception:
            pass

    def _start_phase_timer(self, seconds: float) -> None:
        self._phase_until = self.get_clock().now() + rclpy.duration.Duration(seconds=seconds)
        self._stop_cmd()

    def _phase_timer_done(self) -> bool:
        if self._phase_until is None:
            return True
        if self.get_clock().now() >= self._phase_until:
            self._phase_until = None
            return True
        return False

    def _at_yaw(self, gyaw: float, tol: float | None = None) -> bool:
        limit = self._nav.yaw_tolerance if tol is None else tol
        return abs(normalize_angle(gyaw - self._yaw)) <= limit

    def _publish_rotate_to(self, gyaw: float) -> None:
        err = normalize_angle(gyaw - self._yaw)
        cmd = Twist()
        if abs(err) > self._nav.rotate_stop_rad:
            cmd.angular.z = max(-0.6, min(0.6, 1.5 * err))
        self._publish_cmd(cmd)

    def _publish_lateral_at_yaw(self, target_y: float, gyaw: float) -> None:
        if not self._at_yaw(gyaw, self._nav.panel_yaw_tolerance):
            self._publish_rotate_to(gyaw)
            return
        along = (target_y - self._y) * math.sin(gyaw)
        if abs(along) <= self._nav.drive_stop_m:
            self._stop_cmd()
            return
        cmd = Twist()
        cmd.linear.x = max(-0.2, min(0.2, 0.8 * along))
        self._publish_cmd(cmd)

    def _publish_corridor_lineup(self, gx: float, py: float, pyaw: float) -> None:
        lineup = self._nav.lineup_tolerance
        if abs(self._y - py) > lineup or not self._at_yaw(pyaw, self._nav.yaw_tolerance):
            dx = gx - self._x
            dy = py - self._y
            dist = math.hypot(dx, dy)
            heading_err = normalize_angle(math.atan2(dy, dx) - self._yaw)
            cmd = Twist()
            if abs(heading_err) > self._nav.turn_threshold_rad:
                cmd.angular.z = max(-0.6, min(0.6, 1.5 * heading_err))
            else:
                cmd.linear.x = max(0.0, min(0.2, 0.8 * dist))
            self._publish_cmd(cmd)
            return
        dx = gx - self._x
        if abs(dx) <= lineup:
            self._stop_cmd()
            return
        cmd = Twist()
        cmd.linear.x = max(-0.2, min(0.2, 0.8 * dx))
        self._publish_cmd(cmd)

    def _begin_nav_to_bay(self) -> None:
        bay = self._current_bay()
        if bay is None:
            self._finish_mission("No bays to visit - stopped.")
            return
        remaining = sum(1 for b in self._bays if b.bay_id not in self._scanned)
        self._write_log(
            f"Nav2 -> bay {bay.bay_id} (x={bay.x:.2f}) "
            f"[{remaining} unchecked]."
        )
        self._send_nav_goal(bay.x, self._layout.patrol_y, self._layout.patrol_yaw)

    def _begin_scan(self) -> None:
        bay = self._current_bay()
        if bay is None:
            return
        self._stop_x = bay.x
        self._gauge_psi = None
        self._gauge_bay_id = None
        req = Int32()
        req.data = bay.bay_id
        self._pub_scan.publish(req)
        self._set_active_bay(bay.bay_id, "scan")
        self._phase = Phase.SCAN_BAY
        self._start_phase_timer(self._scan_dwell)
        self._write_log(f"Bay {bay.bay_id} arrived - scanning.")

    def _after_scan(self) -> None:
        bay = self._current_bay()
        if bay is None:
            return
        self._scanned.add(bay.bay_id)
        psi = self._gauge_psi if self._gauge_psi is not None else 45.0
        self._write_log(
            f"Bay {bay.bay_id} gauge read: {psi:.0f} PSI "
            f"(threshold {self._threshold:.0f})"
        )
        if psi > self._threshold:
            self._write_log(f"Bay {bay.bay_id} NOT OK - fixing now (already at bay).")
            self._begin_local_panel_approach(bay)
        else:
            self._inspected.add(bay.bay_id)
            self._write_log(f"Bay {bay.bay_id} OK.")
            self._set_active_bay(None, "")
            self._goto_next_work()

    def _begin_spine_nav(self) -> None:
        bay = self._current_bay()
        if bay is None:
            self._finish_mission("Panel fix done but no active bay - stopped.")
            return
        self._stop_cmd()
        try:
            self._navigator.cancelTask()
        except Exception:
            pass
        self._phase = Phase.NAV_TO_SPINE
        self._set_active_bay(bay.bay_id, "retreat")
        self._write_log(
            f"Bay {bay.bay_id} Nav2 -> spine (x={bay.x:.2f}, y={self._layout.patrol_y:.2f})."
        )
        self._send_nav_goal(bay.x, self._layout.patrol_y, self._layout.patrol_yaw)

    def _begin_local_retreat(self) -> None:
        bay = self._current_bay()
        if bay is None:
            self._finish_mission()
            return
        self._cancel_nav()
        self._stop_cmd()
        self._phase = Phase.RETREAT_TO_CENTER
        self._set_maneuver_step("backout")
        self._set_active_bay(bay.bay_id, "retreat")
        self._write_log(f"Bay {bay.bay_id} retreat to spine (back out + turn).")

    def _publish_drive_along_x(self, target_x: float, gyaw: float) -> None:
        if not self._at_yaw(gyaw, self._nav.yaw_tolerance):
            self._publish_rotate_to(gyaw)
            return
        dx = target_x - self._x
        if abs(dx) <= self._nav.drive_stop_m:
            self._stop_cmd()
            return
        cmd = Twist()
        cmd.linear.x = max(-0.2, min(0.2, 0.8 * dx))
        self._publish_cmd(cmd)

    def _tick_approach_panel(self) -> None:
        bay = self._current_bay()
        if bay is None:
            return
        px, py, pyaw = self._panel_goal(bay)
        lineup_x = bay.x
        patrol_y = self._layout.patrol_y
        patrol_yaw = self._layout.patrol_yaw
        lineup = self._nav.lineup_tolerance

        if self._maneuver_stuck():
            self.get_logger().warn(
                f"Bay {bay.bay_id} approach step '{self._maneuver_step}' stuck; advancing."
            )
            if self._maneuver_step == "lineup":
                self._set_maneuver_step("turn")
                self._write_log(f"Bay {bay.bay_id} turn toward switch (stuck recovery).")
            elif self._maneuver_step in ("turn", "sidestep", "align_x"):
                self._set_maneuver_step("final")
            elif self._maneuver_step == "final":
                self._begin_flip(bay)
            return

        if self._maneuver_step == "lineup":
            lined_up = (
                abs(self._x - lineup_x) <= lineup
                and abs(self._y - patrol_y) <= lineup
                and self._at_yaw(patrol_yaw, self._nav.yaw_tolerance)
            )
            if lined_up:
                self._set_maneuver_step("turn")
                self._write_log(f"Bay {bay.bay_id} turn toward switch.")
            else:
                self._publish_corridor_lineup(lineup_x, patrol_y, patrol_yaw)
            return
        if self._maneuver_step == "turn":
            if self._at_yaw(pyaw, self._nav.panel_yaw_tolerance):
                self._set_maneuver_step("sidestep")
                self._write_log(f"Bay {bay.bay_id} sidestep to switch.")
            else:
                self._publish_rotate_to(pyaw)
            return
        if self._maneuver_step == "sidestep":
            if abs(self._y - py) <= self._nav.panel_position_tolerance:
                self._set_maneuver_step("align_x")
                self._write_log(f"Bay {bay.bay_id} align x at panel.")
            else:
                self._publish_lateral_at_yaw(py, pyaw)
            return
        if self._maneuver_step == "align_x":
            if abs(self._x - px) <= lineup:
                self._set_maneuver_step("final")
            else:
                self._publish_drive_along_x(px, patrol_yaw)
            return
        if self._maneuver_step == "final":
            if self._at_panel_pose(bay, relaxed=True):
                self._begin_flip(bay)
            elif not self._at_yaw(pyaw, self._nav.panel_yaw_tolerance):
                self._publish_rotate_to(pyaw)
            elif abs(self._y - py) > self._nav.panel_position_tolerance:
                self._publish_lateral_at_yaw(py, pyaw)
            else:
                self._publish_drive_along_x(px, patrol_yaw)
            return

    def _tick_retreat(self) -> None:
        bay = self._current_bay()
        if bay is None:
            return
        patrol_y = self._layout.patrol_y
        patrol_yaw = self._layout.patrol_yaw
        approach_yaw = self._layout.approach_yaw

        if self._maneuver_stuck():
            self.get_logger().warn(f"Bay {bay.bay_id} retreat stuck; continuing mission.")
            self._complete_bay_fix()
            return

        if self._maneuver_step == "backout":
            if abs(self._y - patrol_y) <= self._nav.panel_position_tolerance:
                self._set_maneuver_step("turn")
                self._write_log(f"Bay {bay.bay_id} retreat - turn to corridor heading.")
            else:
                self._publish_lateral_at_yaw(patrol_y, approach_yaw)
            return
        if self._maneuver_step == "turn":
            if self._at_yaw(patrol_yaw, self._nav.panel_yaw_tolerance):
                on_spine = (
                    abs(self._x - self._stop_x) <= self._nav.goal_tolerance
                    and abs(self._y - patrol_y) <= self._nav.panel_position_tolerance
                )
                if on_spine:
                    self._stop_cmd()
                    self._write_log(f"Bay {bay.bay_id} on spine - next bay.")
                    self._complete_bay_fix()
                else:
                    self._set_maneuver_step("lineup")
            else:
                self._publish_rotate_to(patrol_yaw)
            return
        if self._maneuver_step == "lineup":
            if (
                abs(self._x - self._stop_x) <= self._nav.goal_tolerance
                and abs(self._y - patrol_y) <= self._nav.panel_position_tolerance
                and self._at_yaw(patrol_yaw, self._nav.yaw_tolerance)
            ):
                self._stop_cmd()
                self._write_log(f"Bay {bay.bay_id} on spine - next bay.")
                self._complete_bay_fix()
            else:
                self._publish_corridor_lineup(self._stop_x, patrol_y, patrol_yaw)

    def _tick(self) -> None:
        if self._phase == Phase.DONE:
            self._stop_cmd()
            return

        if not self._nav2_ready:
            return

        if not self._started:
            self._started = True
            self._begin_nav_to_bay()

        self._update_pose_from_tf()

        if self._phase in (
            Phase.NAV_TO_BAY,
            Phase.NAV_TO_PANEL,
            Phase.NAV_TO_SPINE,
            Phase.NAV_TO_EXIT,
        ):
            nav_result = self._poll_nav()
            if nav_result is None:
                return
            if not nav_result:
                if self._phase == Phase.NAV_TO_PANEL:
                    bay = self._current_bay()
                    if bay is not None:
                        self._write_log(
                            "Panel Nav2 could not reach bay spine - local approach."
                        )
                        self._cancel_nav()
                        self._phase = Phase.APPROACH_PANEL
                        self._set_maneuver_step("lineup")
                        self._set_active_bay(bay.bay_id, "approach")
                    self._nav_failures = 0
                    return
                self._nav_failures += 1
                if self._nav_failures < 2:
                    self.get_logger().warn("Nav2 goal failed; retrying once.")
                    if self._phase == Phase.NAV_TO_BAY:
                        self._begin_nav_to_bay()
                    elif self._phase == Phase.NAV_TO_SPINE:
                        self._begin_spine_nav()
                    else:
                        self._send_nav_goal(
                            self._exit_x, self._layout.patrol_y, self._layout.patrol_yaw
                        )
                    return
                self.get_logger().error("Nav2 goal failed after retry.")
                self._nav_failures = 0
                if self._phase == Phase.NAV_TO_SPINE:
                    self._begin_local_retreat()
                    return
                if self._phase == Phase.NAV_TO_BAY:
                    if self._fix_after_nav:
                        self._fix_after_nav = False
                        bay = self._current_bay()
                        if bay is not None:
                            self._write_log(
                                f"Bay {bay.bay_id} fix Nav2 failed - local drive to spine."
                            )
                            self._cancel_nav()
                            self._phase = Phase.APPROACH_PANEL
                            self._set_maneuver_step("lineup")
                            self._set_active_bay(bay.bay_id, "approach")
                        self._nav_failures = 0
                        return
                    skip = self._current_bay()
                    if skip is not None:
                        self._scanned.add(skip.bay_id)
                        self._write_log(
                            f"Bay {skip.bay_id} Nav2 failed - skipping scan."
                        )
                    self._goto_next_work()
                    return
                self._finish_mission()
                return
            self._nav_failures = 0
            if self._phase == Phase.NAV_TO_BAY:
                if self._fix_after_nav:
                    self._fix_after_nav = False
                    bay = self._current_bay()
                    if bay is None:
                        return
                    self._write_log(f"Bay {bay.bay_id} at spine - starting panel approach.")
                    self._begin_local_panel_approach(bay)
                else:
                    self._begin_scan()
            elif self._phase == Phase.NAV_TO_PANEL:
                bay = self._current_bay()
                if bay is None:
                    return
                self._begin_local_panel_approach(bay)
            elif self._phase == Phase.NAV_TO_SPINE:
                bay = self._current_bay()
                if bay is None:
                    return
                self._write_log(f"Bay {bay.bay_id} rejoin spine.")
                self._complete_bay_fix()
            else:
                self._finish_mission()
            return

        if self._phase in (Phase.SCAN_BAY, Phase.MANIPULATE_SWITCH):
            if self._phase == Phase.SCAN_BAY:
                self._stop_cmd()
            if self._phase == Phase.MANIPULATE_SWITCH:
                self._stop_cmd()
                if self._flip_done:
                    self._phase_until = None
                    self._begin_local_retreat()
                elif self._phase_timer_done():
                    self.get_logger().warn("Flip timeout; continuing.")
                    self._begin_local_retreat()
                return
            if not self._phase_timer_done():
                return
            self._after_scan()
            return

        if self._phase == Phase.APPROACH_PANEL:
            self._tick_approach_panel()
            return
        if self._phase == Phase.RETREAT_TO_CENTER:
            self._tick_retreat()
            return


def main() -> None:
    rclpy.init()
    node = Nav2Inspection()
    if not node._wait_nav2():
        node.destroy_node()
        rclpy.shutdown()
        return
    node.start_mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._navigator.cancelTask()
        node._stop_cmd()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
