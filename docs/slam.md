# SLAM

## Two backends

| Backend | Package | Resume / production | Windows |
|---------|---------|---------------------|---------|
| **simple_slam** | `inspection_robot` (Python) | Interim mapper | Works now |
| **slam_toolbox** | [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | Industry-standard 2D SLAM (Karto SDK + Ceres, loop closure) | Source build (like Nav2) |

`slam_toolbox` is **not** in the ROS 2 Kilted Windows zip. Clone and build it once, then use `-SlamToolbox` for discovery and map saving.

### What you can say on a resume (after building toolbox)

- **2D LiDAR SLAM** with `slam_toolbox` (scan matching, pose graph optimization, loop closure)
- **Occupancy grid mapping** from `/scan` + wheel odometry
- **Map export** to `map.pgm` / `map.yaml` for Nav2 + AMCL localization

`simple_slam` is a teaching/interim fallback — fine for the pipeline, but not a substitute for `slam_toolbox` on a robotics resume.

---

## One-time: install + build slam_toolbox (Windows)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\install_slam_toolbox.ps1
```

Developer PowerShell for VS:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\build_slam_toolbox.ps1
```

Verify:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 pkg list | findstr slam_toolbox
```

Requires the same stack as Nav2: **Visual Studio C++**, **vcpkg** (Ceres, SuiteSparse, TBB). First build often takes 10–30 minutes.

If the build fails on Karto SDK linkage, see [slam_toolbox Windows notes](https://answers.ros.org/question/391068/slam_toolbox-windows-10/) — upstream has had Windows-specific fixes.

---

## Run SLAM (three terminals)

**T1 — Sim**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 launch inspection_robot sim.launch.py use_static_map_tf:=false
```

**T2 — SLAM + RViz**

```powershell
# slam_toolbox (recommended for resume / real SLAM)
. C:\Users\Michael\Projects\Robotics\scripts\run_slam.ps1 -SlamToolbox

# interim fallback
. C:\Users\Michael\Projects\Robotics\scripts\run_slam.ps1
```

**T3 — Drive** (manual test) or run discovery:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_discovery.ps1
```

Save map (keep T1 + T2 running):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\save_map.ps1
```

Output: `ros2_ws/maps/map.pgm` and `map.yaml`.

---

## TF tree

**simple_slam**

- `map` → `odom` (static identity)
- `odom` → `base_footprint` (`gz_ros_bridge`)

**slam_toolbox**

- `map` → `odom` (published by slam_toolbox — scan matching + loop closure)
- `odom` → `base_footprint` (`gz_ros_bridge`)

Do **not** run a static `map`→`odom` publisher with slam_toolbox.

---

## Params

Corridor tuning: `config/corridor_slam_toolbox.yaml` (0.05 m resolution, lower `minimum_travel_distance` for 0.2 m/s robot).

---

## Limits (current sim)

- `/scan` is still **synthetic** (`corridor_scan_sim`) on Windows until `ros_gz` lidar is stable headless.
- slam_toolbox algorithms are real; the sensor model is still the corridor raycast.
- Nav2 inspection uses the **saved** map + AMCL, not live SLAM.

---

## Linux shortcut

On Ubuntu with ROS 2 Kilted:

```bash
sudo apt install ros-kilted-slam-toolbox
ros2 launch inspection_robot slam.launch.py backend:=toolbox
```
