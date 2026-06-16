# RViz for Nav2 (saved map from map_server + AMCL TF). Not simple_slam.
param([switch]$NoWait)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

if (-not $NoWait) {
    $ready = . (Join-Path $PSScriptRoot "wait_nav2_ready.ps1")
    if (-not $ready) {
        Write-Host ""
        Write-Host "Opening RViz anyway. If the map is empty, confirm T2 shows:" -ForegroundColor Yellow
        Write-Host "  nav2_lifecycle_activate: all managed nodes active" -ForegroundColor Yellow
        Write-Host ""
    }
} else {
    Write-Host ""
    Write-Host "Skipping Nav2 wait (-NoWait). T2 should already be up."
}

Write-Host ""
Write-Host "Nav2 RViz view (Fixed Frame: map)."
Write-Host "  Requires run_nav2.ps1 + sim (use_static_map_tf:=false)."
Write-Host "  Do NOT use run_rviz_mission_map.ps1 with Nav2."
Write-Host ""
ros2 launch inspection_robot nav2_map_view.launch.py
