"""Nav2 stack: map_server + AMCL + planner/controller on saved corridor map."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_map_server(context, *args, **kwargs):
    map_path = LaunchConfiguration("map").perform(context).replace("\\", "/")
    return [
        ExecuteProcess(
            cmd=[
                sys.executable,
                "-m",
                "inspection_robot.pgm_map_server",
                "--ros-args",
                "-p",
                f"yaml_filename:={map_path}",
            ],
            name="map_server",
            output="screen",
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    ws_root = os.path.abspath(os.path.join(pkg_share, "..", "..", "..", ".."))
    default_map = os.path.join(ws_root, "maps", "map.yaml")
    params_file = os.path.join(pkg_share, "config", "nav2_params.yaml")

    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    bringup_launch = os.path.join(nav2_bringup_dir, "launch", "bringup_launch.py")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=default_map,
                description="Path to map.yaml (from save_map.ps1)",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=params_file,
                description="Nav2 params for inspection_robot",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Set true only for Gazebo sim clock",
            ),
            OpaqueFunction(function=_launch_map_server),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(bringup_launch),
                launch_arguments={
                    "map": LaunchConfiguration("map"),
                    "params_file": LaunchConfiguration("params_file"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "slam": "False",
                    "use_localization": "True",
                    "autostart": "false",
                    "use_composition": "False",
                    "use_respawn": "False",
                    "use_keepout_zones": "False",
                    "use_speed_zones": "False",
                }.items(),
            ),
            TimerAction(
                period=10.0,
                actions=[
                    ExecuteProcess(
                        cmd=[sys.executable, "-m", "inspection_robot.nav2_lifecycle_activate"],
                        name="nav2_lifecycle_activate",
                        output="screen",
                    )
                ],
            ),
        ]
    )
