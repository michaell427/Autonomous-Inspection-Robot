import os
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _expand_xacro(model_path: str) -> str:
    result = subprocess.run(
        ["xacro", model_path],
        capture_output=True,
        text=True,
        check=True,
    )
    return result.stdout


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    default_model = os.path.join(pkg_share, "urdf", "robot.urdf.xacro")
    rviz_config = os.path.join(pkg_share, "rviz", "display.rviz")

    model_arg = DeclareLaunchArgument(
        "model",
        default_value=default_model,
        description="Absolute path to robot URDF/xacro file",
    )

    robot_description = _expand_xacro(default_model)

    # Python module (no .exe) - avoids Windows file-lock on rebuild
    joint_state_process = ExecuteProcess(
        cmd=[sys.executable, "-m", "inspection_robot.arm_manipulator"],
        name="arm_manipulator",
        output="screen",
    )

    return LaunchDescription(
        [
            model_arg,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            joint_state_process,
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
            ),
        ]
    )
