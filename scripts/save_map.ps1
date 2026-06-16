# Save /map to ros2_ws/maps/ (run while sim + slam are active).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

# Must use pixi Python (3.12), not C:\Python38 - system python cannot load rclpy on Windows.
$PixiPython = "C:\pixi_ws\.pixi\envs\default\python.exe"
if (-not (Test-Path $PixiPython)) {
    Write-Error "Pixi Python not found at $PixiPython. Run setup_ros / install pixi first."
}

$out = Join-Path (Get-Location) "maps"
Write-Host "Saving /map to $out (waiting up to 60s for /map) ..."
& $PixiPython -m inspection_robot.save_map -o $out
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Host "Done. Files: $out\map.pgm, $out\map.yaml"
