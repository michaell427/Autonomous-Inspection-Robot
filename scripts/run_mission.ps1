# Full bay inspection mission (run while run_sim.ps1 is active in another terminal).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")
Write-Host ""
Write-Host "Starting mission (vision perception + controller + log)."
Write-Host "  Requires run_sim.ps1 with corridor_camera_sim (/camera/image_raw)."
Write-Host "  Legacy sim: ros2 launch inspection_robot mission.launch.py use_vision:=false"
Write-Host "  Log file: ros2_ws\logs\mission.log"
Write-Host "  If a previous mission was interrupted, restart sim first:"
Write-Host "    . scripts\stop_all.ps1 ; . scripts\run_sim.ps1"
Write-Host "  Stop: Ctrl+C"
Write-Host ""
ros2 launch inspection_robot mission.launch.py
