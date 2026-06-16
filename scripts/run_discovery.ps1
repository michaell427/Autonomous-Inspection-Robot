# Discovery mission: spine to exit, QR-triggered bay stops (run while run_sim.ps1 is active).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")
Write-Host ""
Write-Host "Starting discovery (vision + bay_registry + discovery_controller)."
Write-Host "  Requires run_sim.ps1 with corridor_camera_sim (/camera/image_raw)."
Write-Host "  Log: ros2_ws\logs\discovery.log"
Write-Host "  Registry: ros2_ws\logs\discovered_bays.yaml"
Write-Host "  Optional map: . scripts\run_rviz_mission_map.ps1"
Write-Host "  If interrupted, restart sim first:"
Write-Host "    . scripts\stop_all.ps1 ; . scripts\run_sim.ps1"
Write-Host "  Stop: Ctrl+C"
Write-Host ""
ros2 launch inspection_robot discovery.launch.py
