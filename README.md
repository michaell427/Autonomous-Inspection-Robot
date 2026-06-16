# Autonomous inspection robot (ROS 2 + Gazebo)

Personal robotics project: a simulated mobile base and arm that maps a plant corridor, patrols equipment bays, reads gauges and QR tags, flips switches when a gauge is out of range, and logs a timestamped mission report with performance metrics.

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
| SLAM + saved map | `simple_slam` (default) or `slam_toolbox` (`run_slam.ps1 -SlamToolbox`); see `docs/slam.md` |
| Waypoint patrol | Working (`patrol_nav`, bays 1-22 m) |
| Mission + bay log | Working (`mission_controller`, [docs/mission.md](docs/mission.md)) |
| Perception (gauge, QR) | Working sim nodes ([docs/perception.md](docs/perception.md); camera later) |
| Arm switch flip | Working (`arm_manipulator`, [docs/manipulation.md](docs/manipulation.md); MoveIt later) |
| Mission metrics report | Working (`mission_metrics`, [docs/full_mission.md](docs/full_mission.md)) |
| Full one-shot mission script | Working (`run_full_mission.ps1`) |
| Demo video | Not recorded yet |
| Full Nav2 / `ros_gz` on Windows | Planned later |

## Quick start (Windows)

Open PowerShell. Use **three terminals** for a live mission with RViz (recommended).

### Live mission + SLAM map (3 terminals)

Watch the occupancy grid build in real time as the robot patrols:

```powershell
# T1
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
# T2 - map builds live on /map
. C:\Users\Michael\Projects\Robotics\scripts\run_rviz_mission_map.ps1
# T3
. C:\Users\Michael\Projects\Robotics\scripts\run_mission.ps1
```

RViz Fixed Frame: `map`. See [docs/roadmap.md](docs/roadmap.md) for real perception + sensor SLAM next steps.

### Live mission + RViz (3 terminals)

Gazebo is headless on Windows - RViz is how you watch the robot move.

**Terminal 1 - sim** (leave running):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

Wait for `gz_ros_bridge`, `corridor_scan_sim`, and `map_to_odom` to start.

**Terminal 2 - RViz** (leave running):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_rviz_mission.ps1
```

Camera follows the robot; shows lidar (`/scan`), bay markers (gauges/switches - red = anomalous), and the URDF. Fixed Frame is `odom` (or `map` after sim restart). On anomaly bays the robot drives to the panel, stops, flips the switch, then returns to the centerline.

**Terminal 3 - mission** (drives the robot; ~2 min):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_mission.ps1
```

Watch the robot patrol bays 1-6 in RViz. Bays 2 and 5 trigger arm switch flips. Log: `ros2_ws/logs/mission.log`.

Do **not** run `run_patrol.ps1` at the same time (both publish `/cmd_vel`).

**After mission** (optional, any terminal):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\report_mission.ps1
```

**Stop everything:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\stop_all.ps1
```

### RViz (robot model only, no sim)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
cd C:\Users\Michael\Projects\Robotics\ros2_ws
. .\install\setup.ps1
ros2 launch inspection_robot display.launch.py
```

### Patrol only (terminal 2, while sim runs)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_patrol.ps1
```

### Full mission - one script (sim + mission + metrics, no RViz)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_full_mission.ps1
```

Opens sim in a new window, runs the mission here, then prints `ros2_ws/logs/mission_report.txt`. See [docs/full_mission.md](docs/full_mission.md).

### Metrics only (after a mission)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\report_mission.ps1
```

### Watch odometry (optional fourth terminal)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 topic echo /odom --field pose.pose.position.x
```

Expect `x` to move roughly 1, 3, 6, 9, 12, 15, 18, 22 along the corridor.

### SLAM + map in RViz

Use `run_slam.ps1` instead of `run_rviz_mission.ps1` in terminal 2. Set Fixed Frame to `map`. See [docs/slam.md](docs/slam.md).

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
| `scripts/run_sim.ps1` | Headless corridor sim (terminal 1) |
| `scripts/run_rviz_mission.ps1` | RViz live view: robot + lidar (terminal 2) |
| `scripts/run_patrol.ps1` | Autonomous waypoint patrol |
| `scripts/run_mission.ps1` | Bay inspection mission + log file |
| `scripts/run_full_mission.ps1` | Sim (new window) + mission + metrics report |
| `scripts/report_mission.ps1` | Print metrics from latest mission.log |
| `scripts/run_slam.ps1` | SLAM + RViz |
| `scripts/save_map.ps1` | Save `/map` to `ros2_ws/maps/` |
| `scripts/stop_all.ps1` | Stop sim, patrol, and leftover ROS/Gazebo |
| `scripts/stop_gazebo.ps1` | Kill stuck Gazebo only |
| `scripts/clean_build.ps1` | Kill stuck processes and rebuild |

## Docs in this repo

- [docs/sim_testing.md](docs/sim_testing.md) - drive and topic tests
- [docs/slam.md](docs/slam.md) - mapping workflow
- [docs/nav_patrol.md](docs/nav_patrol.md) - patrol workflow
- [docs/mission.md](docs/mission.md) - mission state machine + log
- [docs/perception.md](docs/perception.md) - gauge + QR perception nodes
- [docs/manipulation.md](docs/manipulation.md) - arm switch flip trajectories
- [docs/full_mission.md](docs/full_mission.md) - one-shot mission + metrics + demo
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
