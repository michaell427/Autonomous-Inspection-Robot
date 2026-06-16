import os
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_DEFAULT_GAZEBO_ENV = r"C:\Users\Michael\Projects\Robotics\gazebo\.pixi\envs\default"


def _expand_xacro(model_path: str) -> str:
    result = subprocess.run(
        ["xacro", model_path],
        capture_output=True,
        text=True,
        check=True,
    )
    return result.stdout


def _gazebo_bin_dir() -> str:
    root = os.environ.get("GAZEBO_PIXI_ENV", _DEFAULT_GAZEBO_ENV)
    return os.path.join(root, "Library", "bin")


def _gz_executable() -> str:
    bin_dir = _gazebo_bin_dir()
    for name in ("gz.bat", "gz.exe", "gz"):
        path = os.path.join(bin_dir, name)
        if os.path.isfile(path):
            return path
    raise RuntimeError(
        f"Gazebo not found under {bin_dir}. "
        "Run: . C:\\Users\\Michael\\Projects\\Robotics\\scripts\\install_gazebo.ps1"
    )


def _gz_process_env(models_dir: str) -> dict:
    root = os.environ.get("GAZEBO_PIXI_ENV", _DEFAULT_GAZEBO_ENV)
    lib_bin = os.path.join(root, "Library", "bin")
    env_bin = os.path.join(root, "bin")  # ruby.exe (gz.bat needs this)
    scripts_bin = os.path.join(root, "Scripts")
    existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    resource_path = models_dir if not existing else models_dir + os.pathsep + existing

    path_parts = [p for p in (lib_bin, env_bin, scripts_bin) if os.path.isdir(p)]
    path_parts.append(os.environ.get("PATH", ""))
    env = {
        "GZ_SIM_RESOURCE_PATH": resource_path,
        # Gazebo + Ruby (gz.bat) only for this process - do not prepend globally (breaks RViz)
        "PATH": os.pathsep.join(path_parts),
    }
    qt = os.path.join(root, "Library", "plugins", "platforms")
    if os.path.isdir(qt):
        env["QT_QPA_PLATFORM_PLUGIN_PATH"] = qt
    return env


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("inspection_robot")
    bays = os.path.join(pkg_share, "config", "bays.yaml")
    models_dir = os.path.join(pkg_share, "models")
    rviz_config = os.path.join(pkg_share, "rviz", "display.rviz")
    world = LaunchConfiguration("world").perform(context)
    model = LaunchConfiguration("model").perform(context)
    use_rviz = LaunchConfiguration("use_rviz")
    use_gz_bridge = LaunchConfiguration("use_gz_bridge")
    use_synthetic_scan = LaunchConfiguration("use_synthetic_scan")
    use_synthetic_camera = LaunchConfiguration("use_synthetic_camera")
    use_static_map_tf = LaunchConfiguration("use_static_map_tf")

    gz_exe = _gz_executable()
    gz_sim = ExecuteProcess(
        cmd=[gz_exe, "sim", "-s", "-v", "3", world],
        output="screen",
        name="gz_sim",
        additional_env=_gz_process_env(models_dir),
    )

    robot_description = _expand_xacro(model)

    joint_state_process = ExecuteProcess(
        cmd=[sys.executable, "-m", "inspection_robot.arm_manipulator"],
        name="arm_manipulator",
        output="screen",
    )

    bridge_process = ExecuteProcess(
        cmd=[sys.executable, "-m", "inspection_robot.gz_ros_bridge"],
        name="gz_ros_bridge",
        output="screen",
        condition=IfCondition(use_gz_bridge),
    )

    scan_sim_process = ExecuteProcess(
        cmd=[sys.executable, "-m", "inspection_robot.corridor_scan_sim"],
        name="corridor_scan_sim",
        output="screen",
        condition=IfCondition(use_synthetic_scan),
    )

    camera_sim_process = ExecuteProcess(
        cmd=[
            sys.executable,
            "-m",
            "inspection_robot.corridor_camera_sim",
            "--ros-args",
            "-p",
            f"bays_file:={bays}",
        ],
        name="corridor_camera_sim",
        output="screen",
        condition=IfCondition(use_synthetic_camera),
    )

    return [
        gz_sim,
        bridge_process,
        scan_sim_process,
        camera_sim_process,
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_odom",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "map", "--child-frame-id", "odom",
            ],
            condition=IfCondition(use_static_map_tf),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        joint_state_process,
        ExecuteProcess(
            cmd=[
                sys.executable,
                "-m",
                "inspection_robot.bay_markers",
                "--ros-args",
                "-p",
                f"bays_file:={bays}",
            ],
            name="bay_markers",
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
            condition=IfCondition(use_rviz),
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("inspection_robot")
    default_world = os.path.join(pkg_share, "worlds", "corridor.sdf")
    default_model = os.path.join(pkg_share, "urdf", "robot.urdf.xacro")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Path to Gazebo world SDF",
            ),
            DeclareLaunchArgument(
                "model",
                default_value=default_model,
                description="Robot URDF/xacro for RViz / TF",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Start RViz (false by default on Windows due rviz2 crash)",
            ),
            DeclareLaunchArgument(
                "use_gz_bridge",
                default_value="true",
                description="ROS cmd_vel/odom <-> Gazebo via gz_ros_bridge (Windows interim)",
            ),
            DeclareLaunchArgument(
                "use_synthetic_scan",
                default_value="true",
                description="Publish /scan via corridor raycast (gpu_lidar crashes headless Windows)",
            ),
            DeclareLaunchArgument(
                "use_synthetic_camera",
                default_value="true",
                description="Publish /camera/image_raw via corridor_camera_sim (until Gazebo camera works)",
            ),
            DeclareLaunchArgument(
                "use_static_map_tf",
                default_value="true",
                description="Static map->odom TF (set false when AMCL / Nav2 is running)",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
