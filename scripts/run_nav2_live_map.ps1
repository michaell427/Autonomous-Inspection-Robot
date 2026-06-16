# Live Nav2 costmap view (optional T5). Run after T2 Nav2 is active.
param([switch]$NoWait)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

if (-not $NoWait) {
    $ready = . (Join-Path $PSScriptRoot "wait_nav2_ready.ps1")
    if (-not $ready) {
        Write-Host ""
        Write-Host "Opening live map RViz anyway. Confirm T2 shows:" -ForegroundColor Yellow
        Write-Host "  nav2_lifecycle_activate: all managed nodes active" -ForegroundColor Yellow
        Write-Host ""
    }
} else {
    Write-Host ""
    Write-Host "Skipping Nav2 wait (-NoWait). T2 should already be up."
}

Write-Host ""
Write-Host "Nav2 live map RViz (costmaps update as the robot moves)."
Write-Host "  Requires run_nav2.ps1 + sim (use_static_map_tf:=false)."
Write-Host "  Optional: run alongside T3 mission_map RViz or use this instead."
Write-Host "  Shows: /global_costmap/costmap, /local_costmap/costmap, /plan, /particlecloud"
Write-Host ""
ros2 launch inspection_robot nav2_live_map_view.launch.py
