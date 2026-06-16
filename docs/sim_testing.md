# Simulation testing (Windows, headless)

Run corridor sim in **terminal 1**:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

Wait for `Loading SDF world file` and no immediate `process has died`.

## Drive the robot (terminal 2) - with ROS bridge (default)

While `run_sim.ps1` is running (`use_gz_bridge:=true`), open a **new** PowerShell and load ROS (otherwise `ros2` is not found):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
```

Or manually:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
cd C:\Users\Michael\Projects\Robotics\ros2_ws
. .\install\setup.ps1
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}" --once
ros2 topic echo /odom
ros2 topic echo /scan --once
```

## SLAM

See [slam.md](slam.md) - `run_slam.ps1` while sim is running.

Legacy Gazebo-only drive (no bridge): `gz_cmd_vel.ps1`

## Listen to odometry

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\gz_listen.ps1
```

## IMU / odometry (Gazebo transport)

| Topic | Content |
|-------|---------|
| `/model/inspection_robot/odometry` | Wheel odometry from diff-drive |
| `imu` | IMU |

**`/scan`** is published by `corridor_scan_sim` (2D raycast vs corridor walls) while `use_synthetic_scan:=true` (default). Real `gpu_lidar` crashes headless Windows; replace with `ros_gz` later.

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\setup_gazebo.ps1
gz topic -l
gz topic -e -t imu
```

## Stop sim

Ctrl+C in terminal 1, then if needed:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\stop_gazebo.ps1
```

## Next integration step

**`ros_gz`** bridge (Windows build) to expose these as ROS 2 topics (`/cmd_vel`, `/scan`, `/odom`, `/imu`) for SLAM and Nav2.
