# Inspection mission — run after Nav2 is active and RViz looks healthy.
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$Registry = Join-Path (Get-Location) "logs\discovered_bays.yaml"
if (-not (Test-Path $Registry)) {
    Write-Host "No registry at $Registry - run discovery first."
    exit 1
}

. (Join-Path $PSScriptRoot "wait_nav2_ready.ps1")

Write-Host ""
Write-Host "Starting inspection mission (nav2_inspection + perception)."
Write-Host "  Registry: $Registry"
Write-Host "  Log: ros2_ws\logs\nav2_inspection.log"
Write-Host "  Watch T2/T4 for: Nav2 -> bay 1 ..."
Write-Host ""

ros2 launch inspection_robot nav2_mission.launch.py
