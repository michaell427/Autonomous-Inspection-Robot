import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# Non-fixed joints from urdf/robot.urdf.xacro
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


class JointStateZeroPublisher(Node):
    def __init__(self):
        super().__init__("joint_state_zero_publisher")
        self._publisher = self.create_publisher(JointState, "joint_states", 10)
        self._msg = JointState()
        self._msg.name = JOINT_NAMES
        self._msg.position = [0.0] * len(JOINT_NAMES)
        self.create_timer(0.1, self._publish)

    def _publish(self) -> None:
        self._msg.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(self._msg)


def main() -> None:
    rclpy.init()
    node = JointStateZeroPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
