# Live SLAM map + mission RViz (run while run_sim.ps1 + run_mission.ps1 are active).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

Write-Host ""
Write-Host "Live map view: simple_slam + RViz (Fixed Frame: map)."
Write-Host "  Requires run_sim.ps1 in another terminal (publishes /scan, /odom, map->odom TF)."
Write-Host "  Run run_mission.ps1 in a third terminal to watch the map build during patrol."
Write-Host "  Walls fill in as the robot drives; bays and lidar overlay on top."
Write-Host "  Stop: Ctrl+C"
Write-Host ""
ros2 launch inspection_robot map_view.launch.py
