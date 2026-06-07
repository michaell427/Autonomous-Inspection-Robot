# Add Gazebo Sim to PATH (run after setup_ros.ps1 when using ROS + sim).
#   . C:\Users\Michael\Projects\Robotics\scripts\setup_gazebo.ps1

$GazeboDir = "C:\Users\Michael\Projects\Robotics\gazebo"
$PixiEnv = Join-Path $GazeboDir ".pixi\envs\default"

if (-not (Test-Path $PixiEnv)) {
    Write-Error "Gazebo not installed. Run: . C:\Users\Michael\Projects\Robotics\scripts\install_gazebo.ps1"
    return
}

$bins = @(
    (Join-Path $PixiEnv "Library\bin"),
    (Join-Path $PixiEnv "Scripts"),
    (Join-Path $PixiEnv "bin")
)
foreach ($b in $bins) {
    if (Test-Path $b) {
        $env:Path = "$b;$env:Path"
    }
}

$QtPlugins = Join-Path $PixiEnv "Library\plugins\platforms"
if (Test-Path $QtPlugins) {
    $env:QT_QPA_PLATFORM_PLUGIN_PATH = $QtPlugins
}

$gz = Get-Command gz -ErrorAction SilentlyContinue
if ($gz) {
    Write-Host "Gazebo ready: $($gz.Source)"
} else {
    Write-Warning "gz not on PATH - check gazebo\.pixi\envs\default"
}
