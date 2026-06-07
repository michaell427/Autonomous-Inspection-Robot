# Source ROS 2 + this workspace in a *second* terminal (while run_sim.ps1 runs in the first).
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
. (Join-Path $PSScriptRoot "setup_ros.ps1")
Set-Location (Join-Path $root "ros2_ws")
. .\install\setup.ps1
Write-Host ""
Write-Host "Workspace ready. Examples:"
Write-Host "  ros2 topic list"
Write-Host "  ros2 topic echo /odom"
Write-Host "  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist `"{linear: {x: 0.2}}`" --once"
