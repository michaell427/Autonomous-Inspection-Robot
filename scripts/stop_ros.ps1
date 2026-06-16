# Stop leftover ROS 2 / inspection_robot processes (run before a fresh 3-terminal start).
$ErrorActionPreference = "Stop"
Write-Host "Stopping ROS-related processes ..."
$names = @("python", "python3", "ros2", "rviz2", "amcl", "map_server")
foreach ($name in $names) {
    Get-Process -Name $name -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
}
Get-Process -Name "*nav2*", "*planner*", "*controller*", "*gz*" -ErrorAction SilentlyContinue |
    Stop-Process -Force -ErrorAction SilentlyContinue
Start-Sleep -Seconds 2
Write-Host "Done. Start fresh: sim -> run_nav2_rviz.ps1 -> run_nav2_inspection.ps1"
