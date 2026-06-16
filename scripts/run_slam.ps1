# SLAM + RViz (run while sim or discovery is active in another terminal).
param(
    [switch]$SlamToolbox,
    [switch]$SimTime
)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$backend = if ($SlamToolbox) { "toolbox" } else { "simple" }

if ($SlamToolbox) {
    $prefix = ros2 pkg prefix slam_toolbox 2>$null
    if (-not $prefix) {
        Write-Host "slam_toolbox is not built yet." -ForegroundColor Red
        Write-Host "  . scripts\install_slam_toolbox.ps1"
        Write-Host "  Developer PowerShell for VS:"
        Write-Host "  . scripts\build_slam_toolbox.ps1"
        Write-Host ""
        Write-Host "Falling back to simple_slam for now."
        $backend = "simple"
        $SlamToolbox = $false
    }
}

$simArg = if ($SimTime) { "true" } else { "false" }

Write-Host ""
if ($backend -eq "toolbox") {
    Write-Host "Starting slam_toolbox (Karto + Ceres, loop closure) + RViz."
} else {
    Write-Host "Starting simple_slam (interim) + RViz."
}
Write-Host "  Drive with discovery or /cmd_vel. Save map: save_map.ps1"
Write-Host "  Stop: Ctrl+C in this window."
Write-Host ""

ros2 launch inspection_robot slam.launch.py "backend:=$backend" "use_sim_time:=$simArg"
