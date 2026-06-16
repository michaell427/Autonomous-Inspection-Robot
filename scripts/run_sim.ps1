# Step 3: corridor world (headless Gazebo) + RViz robot view.
#   . C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
#
# Uses setup_ros only - Gazebo paths are set inside sim.launch.py for the gz process
# so ROS/RViz DLLs are not mixed with Gazebo's conda libs.

. "$PSScriptRoot\setup_ros.ps1"
. "$PSScriptRoot\stop_gazebo.ps1"

$env:GAZEBO_PIXI_ENV = "C:\Users\Michael\Projects\Robotics\gazebo\.pixi\envs\default"

$Ws = "C:\Users\Michael\Projects\Robotics\ros2_ws"
Set-Location $Ws

if (-not (Test-Path "$Ws\install\setup.ps1")) {
    Write-Host "Building workspace ..."
    colcon build
    if ($LASTEXITCODE -ne 0) { return }
}

. "$Ws\install\setup.ps1"
ros2 launch inspection_robot sim.launch.py
