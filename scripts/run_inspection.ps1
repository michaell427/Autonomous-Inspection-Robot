# Pass 2 inspection: visit bays from discovered_bays.yaml (run while run_sim.ps1 is active).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$Registry = Join-Path (Split-Path -Parent $PSScriptRoot) "ros2_ws\logs\discovered_bays.yaml"
if (-not (Test-Path $Registry)) {
    Write-Host "No discovery registry at $Registry" -ForegroundColor Red
    Write-Host "Run discovery first: . scripts\run_discovery.ps1"
    exit 1
}

Write-Host ""
Write-Host "Starting inspection pass (discovered bay poses + corridor policy)."
Write-Host "  Registry: $Registry"
Write-Host "  Log: ros2_ws\logs\inspection.log"
Write-Host "  Requires run_sim.ps1 in another terminal."
Write-Host ""
Write-Host "  IMPORTANT: Restart sim after discovery so the robot starts near x=1."
Write-Host "    . scripts\stop_all.ps1 ; . scripts\run_sim.ps1"
Write-Host "  If the robot is already past the last bay (x~22), inspection skips straight to exit."
Write-Host "  Stop: Ctrl+C"
Write-Host ""
ros2 launch inspection_robot inspection.launch.py
