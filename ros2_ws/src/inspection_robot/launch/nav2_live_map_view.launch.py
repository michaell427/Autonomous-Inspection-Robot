"""RViz live Nav2 mapping view: rolling costmaps + plan as the robot moves."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    rviz_config = os.path.join(pkg_share, "rviz", "nav2_live_map.rviz")

    return LaunchDescription(
        [
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_live_map",
                arguments=["-d", rviz_config],
                output="screen",
            ),
        ]
    )
