# Autonomous inspection robot (ROS 2 + Gazebo)

Personal robotics project: a simulated mobile base and arm that maps a plant corridor, patrols equipment bays, reads gauges and QR tags, and flips switches when a gauge is out of range.

**Repo:** [github.com/michaell427/Autonomous-Inspection-Robot](https://github.com/michaell427/Autonomous-Inspection-Robot)

## Goal

After hours, the robot patrols a power-plant-style corridor, builds a map, visits each bay, checks pressure gauges, and uses the arm to flip a switch when a reading is bad. The end state is a full autonomous mission with logging, not manual driving.

## Platform: Windows only

Built and run on native Windows (PowerShell, ROS 2 Kilted Windows binaries, Gazebo via pixi).

- No WSL, Linux, or Docker as the default path.
- Gazebo runs headless (`gz sim -s`); no sim GUI on Windows.
- RViz is used for visualization when stable.

## Current status

| Area | Status |
|------|--------|
| ROS 2 Kilted + pixi | Working at `C:\pixi_ws` |
| URDF + RViz | Working |
| Gazebo corridor sim (headless) | Working |
| ROS bridge (`/cmd_vel`, `/odom`) | Working (`gz_ros_bridge`) |
| `/scan` (synthetic corridor lidar) | Working (`corridor_scan_sim`) |
| SLAM + saved map | Working (`simple_slam`, `ros2_ws/maps/`) |
| Waypoint patrol | Working (`patrol_nav`, bays 1-22 m) |
| Perception (gauge, QR, camera) | Not started |
| State machine + mission log | Not started |
| MoveIt / arm manipulation | Not started |
| Full Nav2 / `ros_gz` on Windows | Planned later |

## Quick start (Windows)

Open PowerShell. Run commands in order in the same window unless noted.

### RViz (robot model only)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
cd C:\Users\Michael\Projects\Robotics\ros2_ws
. .\install\setup.ps1
ros2 launch inspection_robot display.launch.py
```

### Corridor sim (terminal 1)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

### Patrol (terminal 2, while sim runs)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_patrol.ps1
```

### Watch odometry (terminal 3, optional)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 topic echo /odom --field pose.pose.position.x
```

Expect `x` to move roughly 1, 3, 6, 9, 12, 15, 18, 22 along the corridor.

### Stop everything

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\stop_all.ps1
```

## After code changes

Close RViz and any running sim first, then:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
cd C:\Users\Michael\Projects\Robotics\ros2_ws
colcon build
. .\install\setup.ps1
```

Use plain `colcon build` only (not `--symlink-install`; Windows often blocks symlinks).

If build fails with "Permission denied" on a `.exe`:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\clean_build.ps1
```

## First-time setup

1. ROS 2 Kilted under `C:\pixi_ws\ros2-windows\`
2. Pixi env at `C:\pixi_ws` (`pixi install` if `colcon` is missing)
3. Gazebo: `. C:\Users\Michael\Projects\Robotics\scripts\install_gazebo.ps1`
4. Xacro (once): `C:\pixi_ws\.pixi\envs\default\python.exe -m pip install xacro`
5. Build: `. C:\Users\Michael\Projects\Robotics\scripts\clean_build.ps1`

## Helper scripts

| Script | Purpose |
|--------|---------|
| `scripts/setup_ros.ps1` | Source ROS + pixi + Qt |
| `scripts/ros_ws.ps1` | ROS + workspace in a second terminal |
| `scripts/run_sim.ps1` | Headless corridor sim |
| `scripts/run_patrol.ps1` | Autonomous waypoint patrol |
| `scripts/run_slam.ps1` | SLAM + RViz |
| `scripts/save_map.ps1` | Save `/map` to `ros2_ws/maps/` |
| `scripts/stop_all.ps1` | Stop sim, patrol, and leftover ROS/Gazebo |
| `scripts/stop_gazebo.ps1` | Kill stuck Gazebo only |
| `scripts/clean_build.ps1` | Kill stuck processes and rebuild |

## Docs in this repo

- [docs/sim_testing.md](docs/sim_testing.md) - drive and topic tests
- [docs/slam.md](docs/slam.md) - mapping workflow
- [docs/nav_patrol.md](docs/nav_patrol.md) - patrol workflow
- [docs/ros_gz_windows.md](docs/ros_gz_windows.md) - Gazebo bridge notes

## Workspace layout

```
Robotics/
  scripts/
  docs/
  ros2_ws/
    src/inspection_robot/
      urdf/
      launch/
      worlds/
      models/
  gazebo/          (pixi env; not committed)
```

## Install paths (this machine)

| Path | What |
|------|------|
| `C:\pixi_ws\ros2-windows\` | ROS 2 Kilted |
| `C:\pixi_ws\.pixi\envs\default\` | colcon, xacro, Qt for RViz |
| `Robotics\gazebo\.pixi\` | Gazebo Ionic (local, gitignored) |

## External links

- [ROS 2 on Windows](https://docs.ros.org/en/kilted/Installation/Windows-Install-Binary.html)
- [ROS 2 Kilted docs](https://docs.ros.org/en/kilted/)
- [Gazebo Sim](https://gazebosim.org/docs)
- [Nav2](https://navigation.ros.org/)
- [MoveIt 2](https://moveit.picknik.ai/)
