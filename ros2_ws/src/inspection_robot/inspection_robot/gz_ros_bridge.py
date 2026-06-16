"""Lightweight ROS 2 <-> Gazebo bridge for Windows (interim until ros_gz builds).

- Forwards /cmd_vel to Gazebo via gz.bat
- Publishes /odom from wheel integration (Gazebo gz topic echo is unreliable on Windows)
"""

from __future__ import annotations

import math
import os
import subprocess
from concurrent.futures import ThreadPoolExecutor

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

DEFAULT_GZ_ENV_ROOT = r"C:\Users\Michael\Projects\Robotics\gazebo\.pixi\envs\default"
DEFAULT_GZ_BAT = os.path.join(DEFAULT_GZ_ENV_ROOT, "Library", "bin", "gz.bat")
CMD_TOPIC = "/model/inspection_robot/cmd_vel"
ODOM_FRAME = "odom"
BASE_FRAME = "base_footprint"


def _gz_env() -> dict:
    root = os.environ.get("GAZEBO_PIXI_ENV", DEFAULT_GZ_ENV_ROOT)
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join(
        [
            os.path.join(root, "Library", "bin"),
            os.path.join(root, "bin"),
            env.get("PATH", ""),
        ]
    )
    return env


class GzRosBridge(Node):
    def __init__(self) -> None:
        super().__init__("gz_ros_bridge")
        self.declare_parameter("gz_bat", DEFAULT_GZ_BAT)
        self.declare_parameter("cmd_topic", CMD_TOPIC)
        self.declare_parameter("odom_rate_hz", 20.0)

        self._gz_bat = self.get_parameter("gz_bat").get_parameter_value().string_value
        self._cmd_topic = self.get_parameter("cmd_topic").get_parameter_value().string_value
        rate = self.get_parameter("odom_rate_hz").get_parameter_value().double_value

        self._pub_odom = self.create_publisher(Odometry, "odom", 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        # Nav2 collision_monitor publishes /cmd_vel; mission uses /mission/cmd_vel with priority.
        self._mission_cmd_until = self.get_clock().now() - rclpy.duration.Duration(seconds=10.0)
        self.create_subscription(TwistStamped, "cmd_vel", self._on_cmd_vel_stamped, 10)
        self.create_subscription(TwistStamped, "mission/cmd_vel", self._on_mission_cmd_vel, 10)

        self.declare_parameter("initial_x", 1.0)
        self.declare_parameter("initial_y", 0.0)
        self.declare_parameter("initial_yaw", 0.0)

        self._linear_x = 0.0
        self._angular_z = 0.0
        self._x = float(self.get_parameter("initial_x").value)
        self._y = float(self.get_parameter("initial_y").value)
        self._yaw = float(self.get_parameter("initial_yaw").value)
        self._last_time = self.get_clock().now()
        self._pool = ThreadPoolExecutor(max_workers=1)

        period = 1.0 / max(rate, 1.0)
        self.create_timer(period, self._publish_odom)

        self.get_logger().info(
            f"gz_ros_bridge: /cmd_vel -> {self._cmd_topic}, /odom integrated"
        )

    def destroy_node(self) -> bool:
        self._pool.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()

    def _on_mission_cmd_vel(self, msg: TwistStamped) -> None:
        self._mission_cmd_until = self.get_clock().now() + rclpy.duration.Duration(seconds=0.5)
        self._apply_cmd_vel(msg.twist)

    def _on_cmd_vel_stamped(self, msg: TwistStamped) -> None:
        if self.get_clock().now() <= self._mission_cmd_until:
            return
        self._apply_cmd_vel(msg.twist)

    def _apply_cmd_vel(self, msg: Twist) -> None:
        self._linear_x = float(msg.linear.x)
        self._angular_z = float(msg.angular.z)
        payload = f"linear: {{x: {self._linear_x}}}, angular: {{z: {self._angular_z}}}"
        self._pool.submit(self._gz_pub_twist, payload)

    def _gz_pub_twist(self, payload: str) -> None:
        result = subprocess.run(
            [self._gz_bat, "topic", "-t", self._cmd_topic, "-m", "gz.msgs.Twist", "-p", payload],
            capture_output=True,
            text=True,
            timeout=5.0,
            env=_gz_env(),
        )
        if result.returncode != 0:
            self.get_logger().warn(
                f"gz cmd_vel forward failed (code {result.returncode}): "
                f"{(result.stderr or result.stdout or '')[:120]}"
            )

    def _publish_odom(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if dt <= 0.0 or dt > 1.0:
            dt = 0.05

        self._yaw += self._angular_z * dt
        self._x += self._linear_x * math.cos(self._yaw) * dt
        self._y += self._linear_x * math.sin(self._yaw) * dt

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = ODOM_FRAME
        msg.child_frame_id = BASE_FRAME
        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y
        msg.pose.pose.orientation.z = math.sin(self._yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(self._yaw * 0.5)
        msg.twist.twist.linear.x = self._linear_x
        msg.twist.twist.angular.z = self._angular_z
        self._pub_odom.publish(msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = now.to_msg()
        tf_msg.header.frame_id = ODOM_FRAME
        tf_msg.child_frame_id = BASE_FRAME
        tf_msg.transform.translation.x = self._x
        tf_msg.transform.translation.y = self._y
        tf_msg.transform.rotation.z = math.sin(self._yaw * 0.5)
        tf_msg.transform.rotation.w = math.cos(self._yaw * 0.5)
        self._tf_broadcaster.sendTransform(tf_msg)


def main() -> None:
    rclpy.init()
    node = GzRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
