"""Arm joint trajectories for switch flip (MoveIt substitute on Windows)."""

from __future__ import annotations

from typing import List, Sequence

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32

JOINT_NAMES = [
    "left_wheel_joint",
    "right_wheel_joint",
    "arm_joint1",
    "arm_joint2",
    "arm_joint3",
    "arm_joint4",
    "arm_joint5",
    "arm_joint6",
    "left_finger_joint",
    "right_finger_joint",
]

HOME = [0.0] * len(JOINT_NAMES)
REACH = [0.0, 0.0, 0.55, -0.95, 1.15, 0.35, 0.0, 0.4, 0.02, 0.02]
FLIP = [0.0, 0.0, 0.55, -0.95, 1.15, 0.35, 0.0, 1.35, 0.01, 0.01]


def _lerp(a: Sequence[float], b: Sequence[float], t: float) -> List[float]:
    return [x + (y - x) * t for x, y in zip(a, b)]


class ArmManipulator(Node):
    def __init__(self) -> None:
        super().__init__("arm_manipulator")
        self.declare_parameter("step_sec", 0.05)
        self.declare_parameter("segment_steps", 40)

        self._step = float(self.get_parameter("step_sec").value)
        self._segment_steps = int(self.get_parameter("segment_steps").value)
        self._positions = list(HOME)
        self._target_bay: int | None = None
        self._segments: List[tuple[List[float], List[float]]] = []
        self._seg_index = 0
        self._step_index = 0
        self._busy = False

        self._pub_js = self.create_publisher(JointState, "joint_states", 10)
        self._pub_done = self.create_publisher(Bool, "manipulation/flip_done", 10)
        self.create_subscription(Int32, "manipulation/flip_switch", self._on_flip, 10)
        self.create_timer(self._step, self._tick)

        self.get_logger().info("arm_manipulator: joint_states + flip_switch (MoveIt later)")

    def _on_flip(self, msg: Int32) -> None:
        if self._busy:
            self.get_logger().warn(f"Busy; ignoring flip request for bay {msg.data}")
            return
        self._target_bay = int(msg.data)
        self._segments = [
            (list(self._positions), REACH),
            (REACH, FLIP),
            (FLIP, REACH),
            (REACH, HOME),
        ]
        self._seg_index = 0
        self._step_index = 0
        self._busy = True
        line = f"Switch flip started for bay {self._target_bay}"
        self.get_logger().info(line)
        print(line, flush=True)

    def _publish_js(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = list(self._positions)
        self._pub_js.publish(msg)

    def _finish_flip(self, success: bool) -> None:
        done = Bool()
        done.data = success
        self._pub_done.publish(done)
        if success and self._target_bay is not None:
            line = f"Switch flip complete for bay {self._target_bay}"
            self.get_logger().info(line)
            print(line, flush=True)
        self._target_bay = None
        self._segments = []
        self._busy = False

    def _tick(self) -> None:
        if not self._busy:
            self._publish_js()
            return

        start, end = self._segments[self._seg_index]
        t = (self._step_index + 1) / self._segment_steps
        self._positions = _lerp(start, end, t)
        self._publish_js()
        self._step_index += 1

        if self._step_index >= self._segment_steps:
            self._positions = list(end)
            self._seg_index += 1
            self._step_index = 0
            if self._seg_index >= len(self._segments):
                self._finish_flip(True)


def main() -> None:
    rclpy.init()
    node = ArmManipulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
