"""Activate Nav2 lifecycle nodes without lifecycle_manager (Windows workaround)."""

from __future__ import annotations

import sys
import time

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

LOCALIZATION = ("amcl",)
NAVIGATION = (
    "controller_server",
    "smoother_server",
    "planner_server",
    "route_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
    # docking_server omitted — not used for corridor inspection; can crash on Windows
)

_TRANSITIONS = {
    "configure": Transition.TRANSITION_CONFIGURE,
    "activate": Transition.TRANSITION_ACTIVATE,
}


class Nav2LifecycleActivate(Node):
    def __init__(self) -> None:
        super().__init__("nav2_lifecycle_activate")
        self._change_state_clients: dict[str, rclpy.client.Client] = {}
        self._get_state_clients: dict[str, rclpy.client.Client] = {}

    def _change_client(self, node: str) -> rclpy.client.Client:
        if node not in self._change_state_clients:
            self._change_state_clients[node] = self.create_client(
                ChangeState, f"/{node}/change_state"
            )
        return self._change_state_clients[node]

    def _get_client(self, node: str) -> rclpy.client.Client:
        if node not in self._get_state_clients:
            self._get_state_clients[node] = self.create_client(
                GetState, f"/{node}/get_state"
            )
        return self._get_state_clients[node]

    def _wait_for_service(self, client: rclpy.client.Client, timeout: float = 60.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.5):
                return True
            rclpy.spin_once(self, timeout_sec=0.0)
        return False

    def _get_state(self, node: str) -> str | None:
        client = self._get_client(node)
        if not self._wait_for_service(client, timeout=10.0):
            return None
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            return None
        return future.result().current_state.label

    def _set_transition(self, node: str, transition: str, timeout: float = 60.0) -> bool:
        client = self._change_client(node)
        if not self._wait_for_service(client, timeout=timeout):
            return False
        req = ChangeState.Request()
        req.transition.id = _TRANSITIONS[transition]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            return False
        return future.result().success

    def _bringup_node(self, node: str) -> None:
        print(f"nav2_lifecycle_activate: waiting for /{node} ...", flush=True)
        deadline = time.monotonic() + 90.0
        state: str | None = None
        while time.monotonic() < deadline:
            state = self._get_state(node)
            if state is not None:
                break
            time.sleep(0.5)
        if state is None:
            raise RuntimeError(f"Timed out waiting for lifecycle node /{node}")

        if state == "active":
            print(f"nav2_lifecycle_activate: /{node} already active", flush=True)
            return
        if state == "inactive":
            print(f"nav2_lifecycle_activate: /{node} -> activate", flush=True)
            if not self._set_transition(node, "activate"):
                raise RuntimeError(f"Failed transition activate on /{node}")
            return
        if state == "unconfigured":
            for transition in ("configure", "activate"):
                print(f"nav2_lifecycle_activate: /{node} -> {transition}", flush=True)
                if not self._set_transition(node, transition):
                    raise RuntimeError(f"Failed transition {transition} on /{node}")
            return
        raise RuntimeError(f"Unexpected lifecycle state '{state}' on /{node}")

    def bringup(self, nodes: tuple[str, ...]) -> None:
        for node in nodes:
            self._bringup_node(node)


def main() -> None:
    print("nav2_lifecycle_activate: sleeping 3s for nodes to register ...", flush=True)
    time.sleep(3.0)
    rclpy.init()
    node = Nav2LifecycleActivate()
    try:
        node.bringup(LOCALIZATION)
        time.sleep(1.0)
        node.bringup(NAVIGATION)
    except RuntimeError as exc:
        print(f"nav2_lifecycle_activate: ERROR: {exc}", flush=True)
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print("nav2_lifecycle_activate: all managed nodes active", flush=True)


if __name__ == "__main__":
    main()
