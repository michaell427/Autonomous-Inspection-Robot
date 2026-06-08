# Print metrics from the latest completed mission.log entry.
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$Log = "C:\Users\Michael\Projects\Robotics\ros2_ws\logs\mission.log"
$Report = "C:\Users\Michael\Projects\Robotics\ros2_ws\logs\mission_report.txt"

if (-not (Test-Path $Log)) {
    Write-Host "No mission log yet. Run run_mission.ps1 or run_full_mission.ps1 first."
    exit 1
}

Write-Host ""
C:\pixi_ws\.pixi\envs\default\python.exe -m inspection_robot.mission_metrics `
    --log $Log `
    --out $Report
Write-Host ""
