# Autonomous corridor patrol (run while run_sim.ps1 + slam.map are not required; needs /odom).
# Uses saved map frame via static map->odom in sim stack (gz_ros_bridge publishes odom->base).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")
Write-Host ""
Write-Host "Starting patrol_nav. Requires run_sim.ps1 in another terminal."
Write-Host "  Stop: Ctrl+C"
Write-Host ""
ros2 launch inspection_robot patrol.launch.py
