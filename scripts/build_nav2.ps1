# Build Nav2 from source. Run after Launch-VsDevShell.ps1 -Arch amd64
$ErrorActionPreference = "Stop"
$Root = "C:\Users\Michael\Projects\Robotics"
$PixiPython = "C:\pixi_ws\.pixi\envs\default\python.exe"
$PixiEnv = "C:\pixi_ws\.pixi\envs\default"
$VsCmake = "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"

if (-not $env:VisualStudioVersion) {
    Write-Host "ERROR: VisualStudioVersion is not set." -ForegroundColor Red
    Write-Host "Run:"
    Write-Host '  & "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64'
    exit 1
}

$VcpkgPrefix = Join-Path $Root "deps\vcpkg\installed\x64-windows"
$Nav2Src = Join-Path $Root "ros2_ws\src\navigation2"
if (-not (Test-Path $Nav2Src)) {
    Write-Host "navigation2 not cloned. Run install_nav2.ps1 first."
    exit 1
}

if (-not (Test-Path $PixiPython)) {
    Write-Host "Pixi Python not found at $PixiPython"
    exit 1
}

# Pixi python for ament; keep System32 for PowerShell.
$env:Path = @(
    "$env:SystemRoot\System32",
    "$env:SystemRoot\System32\WindowsPowerShell\v1.0",
    $PixiEnv,
    (Join-Path $PixiEnv "Scripts"),
    (Join-Path $PixiEnv "Library\bin"),
    $env:Path
) -join ";"
$env:PYTHON_EXECUTABLE = $PixiPython

. (Join-Path $Root "scripts\setup_ros.ps1")
Set-Location (Join-Path $Root "ros2_ws")

if (Test-Path $VcpkgPrefix) {
    $env:CMAKE_PREFIX_PATH = "$VcpkgPrefix;$env:CMAKE_PREFIX_PATH"
    $env:Path = "$(Join-Path $VcpkgPrefix 'bin');$env:Path"
    $env:LIB = "$(Join-Path $VcpkgPrefix 'lib');$env:LIB"
    Write-Host "  vcpkg: $VcpkgPrefix (GraphicsMagick, Ceres, gflags)"
} else {
    Write-Host "  vcpkg: not found - run scripts\install_graphicsmagick.ps1 if nav2_map_server fails"
}

# VS CMake knows "Visual Studio 18 2026"; must beat pixi cmake 3.28 on PATH.
if (Test-Path $VsCmake) {
    $VsCmakeDir = Split-Path $VsCmake
    $env:Path = "$VsCmakeDir;$env:Path"
    $cmakeCheck = & $VsCmake --version 2>&1 | Select-Object -First 1
    Write-Host "  CMake: $cmakeCheck"
}

$PyCmake = $PixiPython -replace "\\", "/"
$OpenCvDir = (Join-Path $PixiEnv "Library\cmake\x64\vc16\lib") -replace "\\", "/"
$CmakeArgs = @(
    "-DCMAKE_BUILD_TYPE=Release",
    "-DPython3_EXECUTABLE=$PyCmake",
    "-DBUILD_TESTING=OFF",
    "-DBTCPP_GROOT_INTERFACE=OFF",
    "-DBTCPP_SQLITE_LOGGING=OFF",
    "-DBTCPP_BUILD_TOOLS=OFF",
    "-DBTCPP_EXAMPLES=OFF",
    "-DCV_BRIDGE_DISABLE_PYTHON=ON",
    "-DOpenCV_DIR=$OpenCvDir"
)

Write-Host "Building Nav2 (30-90 min first time) ..."
Write-Host "  Python: $PixiPython"
if ($env:VisualStudioVersion -like "18.*") {
    Write-Host "  VS 2026 + VS CMake (colcon patched for 18.0)"
}

# One colcon at a time; parallel MSBuild inside nav2_behavior_tree can lock .obj files.
colcon build --packages-up-to nav2_bringup --parallel-workers 1 --cmake-args @CmakeArgs
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

. .\install\setup.ps1
Write-Host ""
Write-Host "Nav2 build finished. Verify:"
Write-Host "  ros2 pkg list | Select-String nav2_bringup"
