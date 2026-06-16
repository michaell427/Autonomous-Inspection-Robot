# Perception (Part 3)

Gauge and QR from **camera images** via OpenCV. Legacy config/odom modes remain for debugging.

## Nodes

| Node | Input | Output |
|------|-------|--------|
| `corridor_camera_sim` | `/odom` | `/camera/image_raw`, `/camera/camera_info` |
| `gauge_perception` | `/perception/scan_bay`, `/camera/image_raw` | `/perception/gauge_psi`, `/perception/gauge_bay_id` |
| `qr_perception` | `/camera/image_raw` | `/perception/qr_bay_id` |

### Camera (`corridor_camera_sim`)

Windows interim publisher (like `corridor_scan_sim` for lidar). When the robot is within ~1.1 m of a bay x, renders a panel image with:

- Gauge face + red needle (angle from `bays.yaml`)
- QR code (`BAY-N`) via OpenCV `QRCodeEncoder`

Started by `run_sim.ps1` (`use_synthetic_camera:=true` default).

### Gauge vision

On `scan_bay`, reads latest image, detects red needle angle (`gauge_vision.py`), converts to PSI via `gauge_math.py`.

Fallback to `bays.yaml` needle angles if vision fails (`sim_fallback:=true` default).

### QR vision

Decodes `BAY-N` from image with OpenCV `QRCodeDetector` (`qr_vision.py`).

## Run with mission

```powershell
# T1 - sim (includes corridor_camera_sim)
. scripts\run_sim.ps1

# T2 - mission (vision on by default)
. scripts\run_mission.ps1
```

Log lines show `[vision]` or `[config-fallback]` for gauge reads.

### Legacy sim (no camera)

```powershell
ros2 launch inspection_robot mission.launch.py use_vision:=false
```

### Perception only (debug)

```powershell
. scripts\ros_ws.ps1
ros2 launch inspection_robot perception.launch.py
```

Trigger gauge read:

```powershell
ros2 topic pub /perception/scan_bay std_msgs/msg/Int32 "{data: 2}" --once
ros2 topic echo /perception/gauge_psi --once
```

View camera (optional fourth terminal):

```powershell
ros2 topic hz /camera/image_raw
```

## Upgrade path

Replace `corridor_camera_sim` with Gazebo RGB camera + `ros_gz` bridge. Keep topic names; perception nodes unchanged.
