"""All-in-one Nav2 + mission (prefer split: run_nav2.ps1 + run_nav2_mission.ps1)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    ws_root = os.path.abspath(os.path.join(pkg_share, "..", "..", "..", ".."))

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_vision", default_value="true"),
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(ws_root, "maps", "map.yaml"),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, "launch", "nav2.launch.py")
                ),
                launch_arguments={"map": LaunchConfiguration("map")}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, "launch", "nav2_mission.launch.py")
                ),
            ),
        ]
    )
