import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, OpaqueFunction


def _proc(module: str, bays: str, name: str, extra_params: list | None = None):
    cmd = [
        sys.executable,
        "-m",
        module,
        "--ros-args",
        "-p",
        f"bays_file:={bays}",
    ]
    if extra_params:
        cmd.extend(extra_params)
    return ExecuteProcess(cmd=cmd, name=name, output="screen")


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("inspection_robot")
    bays = os.path.join(pkg_share, "config", "bays.yaml")
    ws_root = os.path.abspath(os.path.join(pkg_share, "..", "..", "..", ".."))
    log_file = os.path.join(ws_root, "logs", "mission.log")

    return [
        _proc("inspection_robot.gauge_perception", bays, "gauge_perception"),
        _proc("inspection_robot.qr_perception", bays, "qr_perception"),
        _proc(
            "inspection_robot.mission_controller",
            bays,
            "mission_controller",
            ["-p", f"log_file:={log_file}"],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
