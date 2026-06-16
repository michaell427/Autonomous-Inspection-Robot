# Navigation / patrol (Windows interim)

**Nav2** is not in the ROS 2 Kilted Windows binary. This project uses **`patrol_nav`**: go-to-goal along waypoints using `/odom` and `/cmd_vel`.

## Run

If `/odom` looks wrong (huge numbers like `10881`), old ROS processes are still running:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\stop_all.ps1
```

Then check: `ros2 topic info /odom -v` should show **Publisher count: 1** (`gz_ros_bridge`).

**Terminal 1 - sim** (publishes `/odom`, `/scan`, accepts `/cmd_vel`):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

**Terminal 2 - patrol**:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_patrol.ps1
```

Optional loop:

```powershell
ros2 launch inspection_robot patrol.launch.py loop:=true
```

Waypoints are in `config/patrol_waypoints.yaml` (bay X positions along the corridor).

## Watch progress

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 topic echo /odom --field pose.pose.position.x
```

Logs in the patrol terminal show `Reached waypoint N`. You should see **x** move roughly **1 -> 3 -> 6 -> 9 -> 12 -> 15 -> 18 -> 22** in the echo terminal (not thousands).

## Later: full Nav2

Build or install Nav2 on Windows, load `ros2_ws/maps/map.yaml`, and replace `patrol_nav` with standard `nav2_bringup`.
