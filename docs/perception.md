# Perception (Part 3)

Sim-based gauge and QR perception for headless Windows. Same ROS topic interface a future camera pipeline will use.

## Nodes

| Node | Input | Output |
|------|-------|--------|
| `gauge_perception` | `/perception/scan_bay` (Int32) | `/perception/gauge_psi` (Float32), `/perception/gauge_bay_id` (Int32) |
| `qr_perception` | `/odom` | `/perception/qr_bay_id` (Int32) |

### Gauge

Needle angles in `config/bays.yaml` match `worlds/corridor.sdf`. PSI is a linear map from angle using `gauge_calibration` in the same file.

```text
PSI = psi_min + (angle - angle_min) * (psi_max - psi_min) / (angle_max - angle_min)
```

Default: 0.3 rad -> 45 PSI, 1.2 rad -> 82 PSI.

### QR

Nearest bay tag by odometry x (within 0.6 m). Stand-in until RGB camera + decoder on Windows.

## Run with mission

`run_mission.ps1` launches perception + mission_controller together.

```powershell
# Terminal 1
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1

# Terminal 2
. C:\Users\Michael\Projects\Robotics\scripts\run_mission.ps1
```

Perception only (debug):

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 launch inspection_robot perception.launch.py
```

Trigger a gauge read manually:

```powershell
ros2 topic pub /perception/scan_bay std_msgs/msg/Int32 "{data: 2}" --once
ros2 topic echo /perception/gauge_psi --once
```

## Upgrade path

Replace internals of `gauge_perception` / `qr_perception` with OpenCV + RGB-D when camera works on Windows. Keep topic names so `mission_controller` stays unchanged.
