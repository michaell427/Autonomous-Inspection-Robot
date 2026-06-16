# Nav2 map-based inspection (requires built Nav2 + saved map + discovery registry).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$Map = (Join-Path (Get-Location) "maps\map.yaml") -replace '\\', '/'
$Registry = Join-Path (Get-Location) "logs\discovered_bays.yaml"

$nav2 = ros2 pkg prefix nav2_bringup 2>$null
if (-not $nav2) {
    Write-Host "Nav2 not built yet." -ForegroundColor Red
    Write-Host "  . scripts\install_nav2.ps1"
    Write-Host "  Open x64 Native Tools Command Prompt for VS 2022"
    Write-Host "  . scripts\build_nav2.ps1"
    Write-Host "See docs\nav2_windows.md"
    exit 1
}

if (-not (Test-Path $Map)) {
    Write-Host "No saved map at $Map" -ForegroundColor Red
    Write-Host "Build map first: discovery + save_map.ps1 (see docs\nav2_windows.md)"
    exit 1
}

if (-not (Test-Path $Registry)) {
    Write-Host "No registry at $Registry - run discovery first."
    exit 1
}

Write-Host ""
Write-Host "All-in-one Nav2 + mission. For RViz without Global Status errors, use split terminals:"
Write-Host "  T2: . scripts\run_nav2.ps1"
Write-Host "  T3: . scripts\run_nav2_rviz.ps1   (waits for map + AMCL)"
Write-Host "  T4: . scripts\run_nav2_mission.ps1"
Write-Host ""
Write-Host "If RViz shows no map / no TF, stale ROS processes may be running."
Write-Host "  Ctrl+C all terminals, then: . scripts\stop_ros.ps1"
Write-Host ""
Write-Host "Nav2 inspection (stack + mission together)."
Write-Host "  Requires sim with use_static_map_tf:=false in another terminal:"
Write-Host "    ros2 launch inspection_robot sim.launch.py use_static_map_tf:=false"
Write-Host "  Map: $Map"
Write-Host "  Registry: $Registry"
Write-Host "  Log: ros2_ws\logs\nav2_inspection.log"
Write-Host ""

ros2 launch inspection_robot nav2_inspection.launch.py "map:=$Map"
