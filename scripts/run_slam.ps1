# SLAM + RViz (run while run_sim.ps1 is active in another terminal).
# This script does NOT exit on its own — it keeps simple_slam + RViz running until you stop it.
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")
Write-Host ""
Write-Host "Starting SLAM (simple_slam + RViz). Drive with /cmd_vel in another terminal."
Write-Host "  Stop: Ctrl+C in this window (close RViz first if it hangs)."
Write-Host ""
ros2 launch inspection_robot slam.launch.py
