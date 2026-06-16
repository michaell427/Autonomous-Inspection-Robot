# Nav2 stack only (map + AMCL + planner). Start mission and RViz in separate terminals.
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$Map = (Join-Path (Get-Location) "maps\map.yaml") -replace '\\', '/'

$nav2 = ros2 pkg prefix nav2_bringup 2>$null
if (-not $nav2) {
    Write-Host "Nav2 not built yet." -ForegroundColor Red
    Write-Host "  . scripts\install_nav2.ps1"
    Write-Host "  . scripts\build_nav2.ps1"
    Write-Host "See docs\nav2_windows.md"
    exit 1
}

if (-not (Test-Path $Map)) {
    Write-Host "No saved map at $Map" -ForegroundColor Red
    Write-Host "Build map first: discovery + save_map.ps1"
    exit 1
}

Write-Host ""
Write-Host "Nav2 stack only (no mission yet)."
Write-Host "  T1: sim with use_static_map_tf:=false"
Write-Host ""
Write-Host '  T2 does NOT exit when ready - it keeps running.'
Write-Host "  Scroll T2 and wait for this exact line (~15-30s after start):"
Write-Host "    nav2_lifecycle_activate: all managed nodes active"
Write-Host '  If you see ERROR or process has died for nav2_lifecycle_activate, T2 failed.'
Write-Host '    Ctrl+C T2, run: . scripts\stop_ros.ps1, restart T1 then T2.'
Write-Host ""
Write-Host "  Then T3: . scripts\run_nav2_rviz.ps1"
Write-Host "  Optional T5: . scripts\run_nav2_live_map.ps1  (live costmaps)"
Write-Host "  Then T4: . scripts\run_nav2_mission.ps1"
Write-Host "  Map: $Map"
Write-Host ""

ros2 launch inspection_robot nav2.launch.py "map:=$($Map)"
