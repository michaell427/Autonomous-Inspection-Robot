# Roadmap - perception, SLAM, discovery -> planned inspection

## Target architecture (agreed direction)

**Option A with a corridor spine during discovery** - not naive "drive forward until QR."

```text
Pass 1 - Discovery (map starts empty)
  SLAM builds /map while robot follows corridor centerline toward exit
  QR vision -> record {bay_id, pose in map} in bay_registry (no pre-listed bay x)
  Optional: gauge read at each stop; panel fix uses local maneuver + rejoin spine
  End when exit reached and expected bays seen (or timeout)

Pass 2 - Inspection (planned)
  Nav2 (or map-based planner) visits discovered bay poses in order
  At each: gauge vision -> threshold -> panel if needed -> log
```

**What stays configured (minimal, not a bay map):**

- Corridor frame: centerline y, patrol yaw, exit x (mission boundary / "true north")
- Policy: `threshold_psi`, panel approach geometry
- Robot limits

**What is discovered at runtime:**

- Bay IDs and poses (from QR + SLAM/odom)
- Occupancy map (from SLAM)

**Why not pure reactive patrol (Option B only):** after panel turns, integrated odom drifts; rejoining a fixed corridor axis + map frame avoids "subjective forward."

**Current mission** (`mission_controller` + `bays.yaml` x list) remains until discovery pass + Nav2 land; it is the interim placeholder.

---

## Where you are now

| Piece | Today | Target |
|-------|--------|--------|
| **Mapping** | `simple_slam`, live map in RViz | Saved map; optional `ros_gz` lidar |
| **Bay positions** | `bays.yaml` x coordinates | `bay_registry` from QR during discovery |
| **Gauge / QR** | Vision on `/camera/image_raw` | Same |
| **When to stop** | Arrive at configured x | QR trigger on spine; planner goals in pass 2 |
| **Path planning** | Custom go-to on odom | Nav2 on saved map + discovered poses |

Nothing new to install for **live map during mission** - use the workflow below.

## Live map during mission (available now)

```powershell
# T1 - sim
. scripts\run_sim.ps1

# T2 - live SLAM map (this window)
. scripts\run_rviz_mission_map.ps1

# T3 - mission
. scripts\run_mission.ps1
```

RViz shows `/map` building in real time, robot model, lidar hits, and bay markers. Fixed Frame: **`map`**.

Save map after a manual drive (optional):

```powershell
. scripts\run_slam.ps1          # SLAM only, if not using map_view
. scripts\save_map.ps1          # -> ros2_ws/maps/
```

## Phase 1 - Perception (done for interim stack)

- `corridor_camera_sim` -> `/camera/image_raw`
- `gauge_perception` + `gauge_vision` - OpenCV needle -> PSI
- `qr_perception` + `qr_vision` - OpenCV QR `BAY-N`
- Optional later: Gazebo RGB camera via `ros_gz`

## Phase 2 - Discovery pass + SLAM (done)

**Goal:** Empty map -> corridor mapped; bays registered from perception, not config.

1. **Mapping run** - `run_rviz_mission_map.ps1` + drive spine to exit; `save_map.ps1` *(optional after discovery)*
2. **`bay_registry`** - on QR decode, store `{id, x, y, yaw}` -> `logs/discovered_bays.yaml` (done)
3. **Discovery mission** - `run_discovery.ps1`: spine to `exit_x`, QR stops, panel fix, rejoin spine (done)
4. Upgrade sensors: `ros_gz` lidar when Windows build works ([ros_gz_windows.md](ros_gz_windows.md))

```powershell
. scripts\run_sim.ps1
. scripts\run_rviz_mission_map.ps1   # optional
. scripts\run_discovery.ps1
```

## Phase 3 - Planned inspection

**Interim (Windows, no Nav2 binary):** `run_inspection.ps1` visits **discovered** bay x poses from `discovered_bays.yaml` + `corridor.yaml` policy. Registry raw QR x gets `qr_registration_offset_x` at load; robot drives the **corridor spine** to each stop (same scan/panel logic as legacy mission).

```powershell
. scripts\run_sim.ps1
. scripts\run_inspection.ps1        # requires prior discovery run
```

**Nav2 (in progress on Windows):**

- Source: `ros2_ws/src/navigation2` (kilted branch) - build with VS C++ ([nav2_windows.md](nav2_windows.md))
- Save map: `save_map.ps1` after discovery + live SLAM
- Launch: `run_nav2_inspection.ps1` (map_server + AMCL + NavfnPlanner + DWB)
- Goals from `discovered_bays.yaml`; panel fix still local `cmd_vel`
- Sim: `use_static_map_tf:=false` when AMCL runs

## Phase 4 - Corridor visuals

- Richer SDF materials, bay equipment meshes, lighting
- Does not block perception or SLAM work

## Topic contract (keep stable)

These topics are the integration boundary - perception upgrades should not change them:

| Topic | Type | Role |
|-------|------|------|
| `/perception/scan_bay` | Int32 | Mission requests gauge read for bay N |
| `/perception/gauge_psi` | Float32 | PSI result |
| `/perception/gauge_bay_id` | Int32 | Which bay was read |
| `/perception/qr_bay_id` | Int32 | QR bay ID |
| `/scan` | LaserScan | SLAM + viz |
| `/map` | OccupancyGrid | SLAM output |
| `/odom` | Odometry | Pose for nav + SLAM |
