import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("inspection_robot")
    waypoints = os.path.join(pkg_share, "config", "patrol_waypoints.yaml")
    loop = LaunchConfiguration("loop").perform(context)

    return [
        ExecuteProcess(
            cmd=[
                sys.executable,
                "-m",
                "inspection_robot.patrol_nav",
                "--ros-args",
                "-p",
                f"waypoints_file:={waypoints}",
                "-p",
                f"loop:={loop}",
            ],
            name="patrol_nav",
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "loop",
                default_value="false",
                description="Repeat patrol after last waypoint",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
