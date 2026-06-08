# Stop sim, SLAM, patrol, RViz, and leftover ROS/Gazebo processes (run before a fresh test).
$ErrorActionPreference = "SilentlyContinue"
. (Join-Path $PSScriptRoot "stop_gazebo.ps1")

$names = @(
    "ros2", "rviz2", "robot_state_publisher", "component_container",
    "static_transform_publisher", "gz_ros_bridge", "joint_state_zero_publisher", "arm_manipulator"
)
foreach ($n in $names) {
    taskkill /F /IM "$n.exe" /T 2>$null | Out-Null
}

Get-Process python -ErrorAction SilentlyContinue |
    Where-Object { $_.Path -like "*pixi*" -or $_.CommandLine -match "inspection_robot" } |
    Stop-Process -Force -ErrorAction SilentlyContinue

Start-Sleep -Seconds 1
Write-Host "Stopped Gazebo and ROS inspection_robot processes. Start fresh with run_sim.ps1"
