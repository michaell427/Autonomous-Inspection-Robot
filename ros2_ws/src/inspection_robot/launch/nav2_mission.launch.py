"""Inspection mission only — start after Nav2 stack is active (see run_nav2_mission.ps1)."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess


def _proc(module: str, name: str, extra_params: list | None = None, bays: str | None = None):
    cmd = [sys.executable, "-m", module, "--ros-args"]
    if bays:
        cmd.extend(["-p", f"bays_file:={bays}"])
    if extra_params:
        cmd.extend(extra_params)
    return ExecuteProcess(cmd=cmd, name=name, output="screen")


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    bays = os.path.join(pkg_share, "config", "bays.yaml")
    corridor = os.path.join(pkg_share, "config", "corridor.yaml")
    ws_root = os.path.abspath(os.path.join(pkg_share, "..", "..", "..", ".."))
    log_file = os.path.join(ws_root, "logs", "nav2_inspection.log")
    registry_file = os.path.join(ws_root, "logs", "discovered_bays.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_vision", default_value="true"),
            _proc(
                "inspection_robot.gauge_perception",
                "gauge_perception",
                ["-p", "use_vision:=true"],
                bays,
            ),
            _proc(
                "inspection_robot.qr_perception",
                "qr_perception",
                ["-p", "use_vision:=true"],
                bays,
            ),
            ExecuteProcess(
                cmd=[
                    sys.executable,
                    "-m",
                    "inspection_robot.nav2_inspection",
                    "--ros-args",
                    "-p",
                    f"registry_file:={registry_file}",
                    "-p",
                    f"corridor_file:={corridor}",
                    "-p",
                    f"log_file:={log_file}",
                ],
                name="nav2_inspection",
                output="screen",
            ),
        ]
    )
