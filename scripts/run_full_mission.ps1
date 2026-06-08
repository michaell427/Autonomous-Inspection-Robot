# One-shot autonomous mission: start sim, wait for /odom, run mission, print metrics.
# Sim opens in a NEW PowerShell window; mission runs here until complete.
#
#   . C:\Users\Michael\Projects\Robotics\scripts\run_full_mission.ps1
#
$ErrorActionPreference = "Stop"
$Root = "C:\Users\Michael\Projects\Robotics"
$SimScript = Join-Path $Root "scripts\run_sim.ps1"
$StopScript = Join-Path $Root "scripts\stop_all.ps1"
$ReportScript = Join-Path $Root "scripts\report_mission.ps1"

Write-Host "=== Full autonomous mission ===" -ForegroundColor Cyan
Write-Host ""

. $StopScript

Write-Host "Starting sim in a new window ..."
Start-Process powershell -ArgumentList @(
    "-NoExit",
    "-Command",
    ". '$SimScript'"
)

. (Join-Path $Root "scripts\ros_ws.ps1")

Write-Host "Waiting for sim /odom publisher (up to 120 s) ..."
$ready = $false
$deadline = (Get-Date).AddSeconds(120)
while ((Get-Date) -lt $deadline) {
    $info = ros2 topic info /odom 2>$null
    if ($info -match "Publisher count: [1-9]") {
        $ready = $true
        break
    }
    Write-Host "  ... still waiting ($( [int](($deadline - (Get-Date)).TotalSeconds) )s left)"
    Start-Sleep -Seconds 3
}

if (-not $ready) {
    Write-Host "Timed out waiting for sim. Check the sim window for errors." -ForegroundColor Red
    exit 1
}

Write-Host "Sim ready. Launching mission (perception + controller) ..."
Write-Host "  Log: ros2_ws\logs\mission.log"
Write-Host ""

ros2 launch inspection_robot mission.launch.py
$missionExit = $LASTEXITCODE

Write-Host ""
Write-Host "=== Mission finished (exit $missionExit) ===" -ForegroundColor Cyan
. $ReportScript

Write-Host "Sim is still running in the other window. Stop with:" -ForegroundColor Yellow
Write-Host "  . $StopScript"

exit $missionExit
