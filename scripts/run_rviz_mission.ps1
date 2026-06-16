# RViz for live mission viewing (run while run_sim.ps1 is active).
# Uses mission.rviz: Fixed Frame odom, camera follows the robot, shows /scan.
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

$RvizConfig = "C:\Users\Michael\Projects\Robotics\ros2_ws\src\inspection_robot\rviz\mission.rviz"
if (-not (Test-Path $RvizConfig)) {
    $RvizConfig = Join-Path (ros2 pkg prefix inspection_robot) "share\inspection_robot\rviz\mission.rviz"
}

Write-Host ""
Write-Host "RViz mission view (Fixed Frame: odom, follows base_footprint, bay markers on /bay_markers)."
Write-Host "  Requires run_sim.ps1 (+ run_mission.ps1 optional) in another terminal."
Write-Host "  If Global Status shows 'map does not exist', set Fixed Frame to 'odom' in the left panel."
Write-Host "  After restarting sim, 'map' also works (static map->odom is published)."
Write-Host ""
ros2 run rviz2 rviz2 -d $RvizConfig
