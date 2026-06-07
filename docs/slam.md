# SLAM (Windows interim)

`slam_toolbox` is not in the ROS 2 Kilted Windows zip. This project uses **`simple_slam`**: a 2D occupancy grid built from `/scan` + `/odom`.

## Run (three terminals)

**1 — Sim**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

**2 — SLAM + RViz** (runs until you **Ctrl+C** — same as `run_sim.ps1`)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_slam.ps1
```

RViz should open; the terminal stays busy while SLAM is active. That is normal.

**3 — Drive**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" --rate 5
```

Drive along the corridor until walls appear in the RViz **Map** display. Stop with Ctrl+C, then save:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\save_map.ps1
```

Keep **sim + SLAM running** when you save. The script uses pixi Python (not system `python`).

Output: `ros2_ws/maps/map.pgm` and `map.yaml`.

## TF tree

- `map` → `odom` (static identity; no loop closure yet)
- `odom` → `base_footprint` (`gz_ros_bridge`)
- `base_footprint` → `lidar_link` (`robot_state_publisher`)

## Limits

- No loop closure or EKF fusion (step 4 stretch goals).
- `/scan` is synthetic (`corridor_scan_sim`), so the map matches the corridor model, not Gazebo meshes.
- Replace with `slam_toolbox` after it builds on Windows or via `ros_gz` + real lidar.
