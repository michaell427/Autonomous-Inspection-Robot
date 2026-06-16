"""Live SLAM map + RViz during mission (run while run_sim.ps1 is active)."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    rviz_config = os.path.join(pkg_share, "rviz", "mission_map.rviz")

    return LaunchDescription(
        [
            ExecuteProcess(
                cmd=[
                    sys.executable,
                    "-m",
                    "inspection_robot.simple_slam",
                    "--ros-args",
                    "-p",
                    "map_publish_hz:=5.0",
                ],
                name="simple_slam",
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
            ),
        ]
    )
