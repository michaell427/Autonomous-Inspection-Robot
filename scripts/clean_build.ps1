# Stop ROS processes and rebuild (fixes locked .exe on Windows).
#   . C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1
#   . C:\Users\Michael\Projects\Robotics\scripts\clean_build.ps1

$Ws = "C:\Users\Michael\Projects\Robotics\ros2_ws"

$names = @(
    'ros2', 'rviz2', 'robot_state_publisher', 'joint_state_zero_publisher'
)
foreach ($n in $names) {
    taskkill /F /IM "$n.exe" /T 2>$null | Out-Null
}
Start-Sleep -Seconds 2

# Old installs may still have this wrapper; safe to delete before rebuild
Get-ChildItem -Path $Ws -Recurse -Filter "joint_state_zero_publisher.exe" -ErrorAction SilentlyContinue |
    Remove-Item -Force -ErrorAction SilentlyContinue

Set-Location $Ws
if (Test-Path build) { Remove-Item -Recurse -Force build }
if (Test-Path install) { Remove-Item -Recurse -Force install }
if (Test-Path log) { Remove-Item -Recurse -Force log }

colcon build
if ($LASTEXITCODE -ne 0) {
    Write-Error "colcon build failed"
    return
}

. .\install\setup.ps1
Write-Host "Build OK. Run: ros2 launch inspection_robot display.launch.py"
