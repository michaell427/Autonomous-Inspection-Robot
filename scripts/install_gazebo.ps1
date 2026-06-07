# Install Gazebo Sim 9 (Ionic) via pixi — separate env from ROS to avoid tinyxml2 conflicts.
# Run once:  . C:\Users\Michael\Projects\Robotics\scripts\install_gazebo.ps1

$GazeboDir = "C:\Users\Michael\Projects\Robotics\gazebo"
$PixiToml = Join-Path $GazeboDir "pixi.toml"

if (-not (Get-Command pixi -ErrorAction SilentlyContinue)) {
    Write-Error "pixi not found. Install from https://pixi.sh/latest/"
    return
}

if (-not (Test-Path $PixiToml)) {
    Write-Error "Missing $PixiToml"
    return
}

Write-Host "Installing Gazebo Ionic (gz-sim 9) + Ruby (for gz.bat) into $GazeboDir ..."
Write-Host "This may download several hundred MB from conda-forge."
Write-Host ""

Set-Location $GazeboDir
pixi install
if ($LASTEXITCODE -ne 0) {
    Write-Error "pixi install failed. See errors above."
    return
}

Write-Host ""
Write-Host "Verifying gz sim ..."
pixi run gz sim --versions 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "Try: pixi run gz sim -v 4 shapes.sdf"
}

Write-Host ""
Write-Host "Done. To use Gazebo in a session:"
Write-Host "  . C:\Users\Michael\Projects\Robotics\scripts\setup_gazebo.ps1"
Write-Host "  gz sim -s -v 4 shapes.sdf"
