"""SLAM for discovery / map building: simple_slam (default) or slam_toolbox (-SlamToolbox)."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("inspection_robot")
    rviz_config = os.path.join(pkg_share, "rviz", "slam.rviz")
    use_rviz = LaunchConfiguration("use_rviz")
    backend = LaunchConfiguration("backend").perform(context).strip()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip()

    actions = []

    if backend == "toolbox":
        slam_params = os.path.join(pkg_share, "config", "corridor_slam_toolbox.yaml")
        slam_toolbox_share = get_package_share_directory("slam_toolbox")
        slam_toolbox_launch = os.path.join(slam_toolbox_share, "launch", "online_async_launch.py")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(slam_toolbox_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "slam_params_file": slam_params,
                }.items(),
            )
        )
    else:
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom",
                arguments=[
                    "--x", "0", "--y", "0", "--z", "0",
                    "--roll", "0", "--pitch", "0", "--yaw", "0",
                    "--frame-id", "map", "--child-frame-id", "odom",
                ],
            )
        )
        actions.append(
            ExecuteProcess(
                cmd=[sys.executable, "-m", "inspection_robot.simple_slam"],
                name="simple_slam",
                output="screen",
            )
        )

    actions.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
            condition=IfCondition(use_rviz),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "backend",
                default_value="simple",
                description="simple = interim Python mapper; toolbox = slam_toolbox (Karto + Ceres)",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Open RViz with map + laser + robot",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Set true only when using Gazebo sim clock",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
