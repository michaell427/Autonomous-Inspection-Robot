# Source ROS 2 (Windows) + pixi build tools for this project.
#   . C:\Users\Michael\Projects\Robotics\scripts\setup_ros.ps1

$PixiWs = "C:\pixi_ws"
$PixiEnv = Join-Path $PixiWs ".pixi\envs\default"
$RosSetup = Join-Path $PixiWs "ros2-windows\local_setup.ps1"

if (-not (Test-Path $RosSetup)) {
    Write-Error "ROS 2 not found at $RosSetup"
    return
}

. $RosSetup

# Pixi conda env: colcon, xacro, and Qt DLLs needed by rviz2 on Windows
$PixiBin = Join-Path $PixiEnv "Scripts"
$PixiLibBin = Join-Path $PixiEnv "Library\bin"
$PixiQtPlugins = Join-Path $PixiEnv "Library\plugins\platforms"

foreach ($dir in @($PixiLibBin, $PixiBin)) {
    if (Test-Path $dir) {
        $env:Path = "$dir;$env:Path"
    }
}

if (Test-Path $PixiQtPlugins) {
    $env:QT_QPA_PLATFORM_PLUGIN_PATH = $PixiQtPlugins
}

# Avoid Zenoh router requirement on Windows (optional; comment out if you use zenoh)
$env:RMW_IMPLEMENTATION = "rmw_fastrtps_cpp"

Write-Host "ROS 2 Kilted (Windows) ready."
Write-Host "  ros2:  $(Get-Command ros2 -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source)"
Write-Host "  colcon: $(if (Get-Command colcon -ErrorAction SilentlyContinue) { 'ok' } else { 'missing' })"
Write-Host "  Qt:    $env:QT_QPA_PLATFORM_PLUGIN_PATH"
Write-Host ""
Write-Host "Close RViz / any ros2 windows before rebuilding."
Write-Host "  cd C:\Users\Michael\Projects\Robotics\ros2_ws"
Write-Host "  colcon build"
Write-Host "  . .\install\setup.ps1"
Write-Host "  ros2 launch inspection_robot display.launch.py"
