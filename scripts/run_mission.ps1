# Full bay inspection mission (run while run_sim.ps1 is active in another terminal).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")
Write-Host ""
Write-Host "Starting mission (perception + controller + log)."
Write-Host "  Log file: ros2_ws\logs\mission.log"
Write-Host "  Stop: Ctrl+C"
Write-Host ""
ros2 launch inspection_robot mission.launch.py
