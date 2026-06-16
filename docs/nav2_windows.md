# Nav2 on Windows (Kilted)

Nav2 is **not** in the ROS 2 Kilted Windows binary. This project vendors `navigation2` (kilted branch) under `ros2_ws/src/navigation2` and builds it on top of your existing `C:\pixi_ws` install.

## Prerequisites

1. **Visual Studio** with **Desktop development with C++** (2019, 2022, or 2026)
   - VS 2026 works; `build_nav2.ps1` passes `-G "Visual Studio 17 2022"` because colcon does not list VS 18 yet.
2. **Disk space**: ~8-15 GB for Nav2 build artifacts
3. **Saved map**: `ros2_ws/maps/map.yaml` + `map.pgm` (see below)

## One-time: clone + build Nav2

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\install_nav2.ps1
```

Then open **Developer PowerShell for VS** (or x64 Native Tools Command Prompt) and run:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\build_nav2.ps1
```

First build can take 30-90 minutes. Verify:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\ros_ws.ps1
ros2 pkg list | findstr nav2_bringup
```

## Create the occupancy grid map

Nav2 plans on a **saved** map (not live `simple_slam` alone).

```powershell
# T1 - sim WITHOUT static map->odom (AMCL will publish map->odom later)
ros2 launch inspection_robot sim.launch.py use_static_map_tf:=false

# T2 - live SLAM while driving discovery
. C:\Users\Michael\Projects\Robotics\scripts\run_rviz_mission_map.ps1

# T3 - discovery (maps corridor + registers bays)
. C:\Users\Michael\Projects\Robotics\scripts\run_discovery.ps1

# T2 - after discovery completes, save map
. C:\Users\Michael\Projects\Robotics\scripts\save_map.ps1
```

Output: `ros2_ws/maps/map.yaml`, `ros2_ws/maps/map.pgm`

## Runtime: vcpkg DLLs on PATH

`map_server` links GraphicsMagick from vcpkg. **`ros_ws.ps1` now prepends** `deps/vcpkg/installed/x64-windows/bin` to `PATH`. If `map_server` dies immediately (exit `3221225781`), open a **new** terminal via `ros_ws.ps1` and relaunch Nav2.

## Nav2 inspection workflow

```powershell
# T1 - sim (no static map TF; AMCL handles localization)
ros2 launch inspection_robot sim.launch.py use_static_map_tf:=false

# T2 - Nav2 stack only (wait for "all managed nodes active")
cd C:\Users\Michael\Projects\Robotics\ros2_ws
. C:\Users\Michael\Projects\Robotics\scripts\run_nav2.ps1

# T3 - RViz (waits for /map + AMCL before opening — avoids Global Status errors)
. C:\Users\Michael\Projects\Robotics\scripts\run_nav2_rviz.ps1

# T4 - inspection mission (robot starts moving here)
. C:\Users\Michael\Projects\Robotics\scripts\run_nav2_mission.ps1

# T5 (optional) - live costmap view as the robot moves
. C:\Users\Michael\Projects\Robotics\scripts\run_nav2_live_map.ps1
```

T5 shows Nav2 **rolling costmaps** (`/global_costmap/costmap`, `/local_costmap/costmap`), the current `/plan`, and AMCL particles. Use it alongside T3 or instead of T3 if you want to watch obstacles update live. It is not SLAM map building — the static `/map` stays fixed; costmaps refresh from lidar.

All-in-one (harder to visualize cleanly): `run_nav2_inspection.ps1` starts stack + mission together.

## What Nav2 does in this project

| Component | Role |
|-----------|------|
| `map_server` | Loads saved occupancy grid |
| `amcl` | Localizes robot on map (`/scan` + `/odom`) |
| `planner_server` | **NavfnPlanner** (A* on global costmap) |
| `controller_server` | **DWB** follows planned path |
| `nav2_inspection` | Sends goals from `discovered_bays.yaml`; returns to spine via Nav2 after panel fix |

Interim spine navigation (`run_inspection.ps1`) remains available until Nav2 is built.

## Params

- `config/nav2_params.yaml` - diff drive, `base_footprint`, max speed 0.2 m/s
- Map must match `simple_slam` origin (resolution 0.05, origin from save)

## After corridor geometry changes

If `corridor.sdf` or `corridor_scan_sim.py` change (walls, bay panels, end caps), **rebuild the saved map** so Nav2’s static layer matches:

```powershell
# T1 sim, then discovery to corridor end, then:
. C:\Users\Michael\Projects\Robotics\scripts\save_map.ps1
```

Restart T2–T4 after saving. Live costmaps (T5) pick up new lidar hits immediately; the static `/map` does not update until you re-run discovery + `save_map.ps1`.

## Troubleshooting

| Issue | Fix |
|-------|-----|
| `VisualStudioVersion is not set` | Run `Launch-VsDevShell.ps1 -Arch amd64` first, or use Developer PowerShell for VS |
| `Unknown / unsupported VS version '18.0'` | Fixed: `build_nav2.ps1` uses VS CMake 4.x + colcon patch for 18.0. Re-run build. |
| `geographic_msgs not found` | Run `install_nav2.ps1` (clones geographic_info tag 1.0.6), then `build_nav2.ps1` again |
| `bond / bondcpp not found` | Run `install_nav2.ps1` (clones bond_core kilted), then `build_nav2.ps1` again |
| `sched_param` / `sched_setscheduler` in nav2_util | Patched in `navigation2/nav2_util/src/node_utils.cpp` (no-op on Windows) |
| `behaviortree_cpp not found` | Run `install_nav2.ps1` (clones BehaviorTree.CPP 4.9.0), then `build_nav2.ps1` again |
| `GRAPHICSMAGICKCPP` missing | Run `scripts\install_graphicsmagick.ps1` (vcpkg), then `build_nav2.ps1` again |
| `diagnostic_updater not found` | Run `install_nav2.ps1` (clones diagnostics ros2-kilted), then `build_nav2.ps1` again |
| `map_io.cpp` const cast on Windows | Patched in `navigation2/nav2_map_server/src/map_io.cpp` |
| `angles not found` | Run `install_nav2.ps1` (clones angles ros2), then `build_nav2.ps1` again |
| `nanoflann not found` | Run `install_graphicsmagick.ps1` (also installs nanoflann via vcpkg), then `build_nav2.ps1` again |
| `nanoflann.hpp` not found (vcpkg installed) | Patched `nav2_route/CMakeLists.txt` to link `nanoflann::nanoflann` |
| `Ceres not found` | Run `install_graphicsmagick.ps1` (also installs ceres via vcpkg), then `build_nav2.ps1` again |
| Ceres missing `SuiteSparse` component | Reinstall `ceres[suitesparse]:x64-windows` via vcpkg (in install script) |
| `gflags::gflags` not found (Ceres/glog) | Patched `nav2_constrained_smoother/CMakeLists.txt` to find gflags/glog before Ceres |
| `cannot open input file 'gflags.lib'` | `build_nav2.ps1` adds vcpkg `lib` to MSVC `LIB` path; `link_directories` in nav2_constrained_smoother |
| `ompl not found` | Run `install_graphicsmagick.ps1` (also installs ompl via vcpkg), then `build_nav2.ps1` again |
| `robin_hood.h` syntax error on MSVC | Patched bad line continuation in `nav2_smac_planner/.../robin_hood.h` |
| `nav2_smac_planner` LNK2019 static members | On Windows, build all SMAC plugins in one DLL; copy as `_2d.dll` / `_lattice.dll` for pluginlib |
| `cv_bridge not found` | Clone `vision_opencv` (rolling) via `install_nav2.ps1`, then rebuild |
| `boost_python312` / cv_bridge cmake fail | `build_nav2.ps1` passes `-DCV_BRIDGE_DISABLE_PYTHON=ON` (C++ only) |
| OpenCV 3 / incompatible with VS 2026 | `build_nav2.ps1` sets `-DOpenCV_DIR=.../pixi/.../x64/vc16/lib` (conda pack has no vc18 entry) |
| `robot_localization not found` | Clone `robot_localization` (kilted-devel) via `install_nav2.ps1`, then rebuild |
| `GeographicLib not found` | `vcpkg install geographiclib` (included in vcpkg prefix used by `build_nav2.ps1`) |
| `boost/circular_buffer.hpp` / `C1128` bigobj | `vcpkg install boost-circular-buffer`; `/bigobj` patch in `robot_localization/CMakeLists.txt` |
| `rl_lib.lib` missing on Windows | Build `rl_lib` as `STATIC` on WIN32 in `robot_localization/CMakeLists.txt` |
| `lifecycle_manager` dies / no `map` frame | Disabled on Windows; `nav2_lifecycle_activate.py` runs lifecycle transitions via CLI |
| `map_server` access violation on configure | Uses `pgm_map_server.py` (Python PGM loader) instead of C++ GraphicsMagick |
| RViz: no `map` frame, map not received, RobotModel/BayMarkers errors | All three mean Nav2 localization is not up: restart T1–T3 after rebuild; wait for `nav2_lifecycle_activate: all managed nodes active` |
| RViz `map` missing with Nav2 | Use `run_nav2_rviz.ps1`, not `run_rviz_mission_map.ps1` (simple_slam has no map→odom TF) |
| `loop_rate.hpp` chrono / `BT::Tree::sleep` on MSVC | Patched in `nav2_behavior_tree/include/.../loop_rate.hpp` |
| `Groot2Publisher` unresolved external | Groot2 disabled on Windows (BT.CPP built without ZeroMQ) |
| `nav2_bringup` not found | Run `build_nav2.ps1` to completion |
| No map file | Run `save_map.ps1` while `/map` is publishing |
| Robot jumps in RViz | Do not run static `map->odom` and AMCL together; use `use_static_map_tf:=false` |
| Robot plans/drives off the map | Re-save map after geometry changes; Nav2 uses `allow_unknown: false`; corridor end caps + bay panel collision in sim |
| Nav2 goals fail after map change | Unknown cells in the spine path — re-run discovery through the full corridor and `save_map.ps1` |
| Goals fail | Check AMCL particles; initial pose is x=1,y=0 in `nav2_params.yaml` |
