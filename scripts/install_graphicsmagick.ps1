# GraphicsMagick for nav2_map_server (not in Windows ROS binary).
$ErrorActionPreference = "Stop"
$Root = "C:\Users\Michael\Projects\Robotics"
$Vcpkg = Join-Path $Root "deps\vcpkg\vcpkg.exe"

if (-not (Test-Path $Vcpkg)) {
    Write-Host "Bootstrapping vcpkg ..."
    git clone --depth 1 https://github.com/microsoft/vcpkg.git (Join-Path $Root "deps\vcpkg")
    & (Join-Path $Root "deps\vcpkg\bootstrap-vcpkg.bat") -disableMetrics
}

Write-Host "Installing graphicsmagick:x64-windows (first time ~15 min) ..."
& $Vcpkg install graphicsmagick:x64-windows
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "Installing nanoflann:x64-windows (nav2_route dependency) ..."
& $Vcpkg install nanoflann:x64-windows
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "Installing ceres[suitesparse]:x64-windows (nav2_constrained_smoother dependency) ..."
& $Vcpkg install "ceres[suitesparse]:x64-windows" --recurse
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "Installing ompl:x64-windows (nav2_smac_planner dependency) ..."
& $Vcpkg install ompl:x64-windows
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host ""
Write-Host "Done. Re-run build_nav2.ps1 from VS Developer PowerShell."
