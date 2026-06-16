# ROS 2 <-> Gazebo on Windows

## Official `ros_gz` (future)

The upstream [ros_gz](https://github.com/gazebosim/ros_gz) (Kilted + Ionic) is **not** in the ROS 2 Windows zip. Building it needs:

1. **Developer PowerShell for Visual Studio**
2. Clone is in `ros2_ws/src/ros_gz` (ignored by default via `COLCON_IGNORE`)
3. Remove `COLCON_IGNORE` and run:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
cd C:\Users\Michael\Projects\Robotics\ros2_ws
colcon build --packages-up-to ros_gz_bridge
```

This may take a long time and can fail on missing Gazebo dev packages.

## Interim bridge: `gz_ros_bridge` (used now)

Package `inspection_robot` includes a small Python node that:

| ROS 2 | Gazebo transport |
|-------|------------------|
| `cmd_vel` (subscribe) | `/model/inspection_robot/cmd_vel` |
| `odom` (publish) | Integrated from `/cmd_vel` (Gazebo `gz topic -e` unreliable on Windows) |
| `scan` (publish) | `corridor_scan_sim` raycast (default); real lidar needs `ros_gz` + non-headless GPU path |

Enabled by default in `sim.launch.py` (`use_gz_bridge:=true`).

### Test (two terminals)

**Terminal 1:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

**Terminal 2:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
cd C:\Users\Michael\Projects\Robotics\ros2_ws
. .\install\setup.ps1
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" --once
ros2 topic echo /odom
```

You should see `/odom` updating while sim runs.

### Disable bridge

```powershell
ros2 launch inspection_robot sim.launch.py use_gz_bridge:=false
```

Then use `gz_cmd_vel.ps1` instead (Gazebo-only, no ROS `/cmd_vel`).

## LiDAR / `/scan`

`gpu_lidar` + `gz-sim-sensors-system` crashes headless Windows (exit `3221225477`). Default sim uses **`corridor_scan_sim`**: `/scan` from 2D raycast vs `corridor.sdf` walls, driven by `/odom`.

After `ros_gz` builds on Windows, try real sensors with `use_synthetic_scan:=false` and bridged Gazebo topics.
