# Build slam_toolbox from source (Windows). Run inside VS Developer PowerShell.
$ErrorActionPreference = "Stop"
$Root = "C:\Users\Michael\Projects\Robotics"
$PixiPython = "C:\pixi_ws\.pixi\envs\default\python.exe"
$PixiEnv = "C:\pixi_ws\.pixi\envs\default"
$VsCmake = "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"

if (-not $env:VisualStudioVersion) {
    $VsShellCandidates = @(
        "${env:ProgramFiles}\Microsoft Visual Studio\18\Community\Common7\Tools\Launch-VsDevShell.ps1",
        "${env:ProgramFiles}\Microsoft Visual Studio\2022\Community\Common7\Tools\Launch-VsDevShell.ps1"
    )
    $VsShell = $VsShellCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($VsShell) {
        Write-Host "Loading Visual Studio dev environment (required for C++ build) ..."
        . $VsShell -Arch amd64 -SkipAutomaticLocation
    }
}
if (-not $env:VisualStudioVersion) {
    Write-Host "ERROR: VisualStudioVersion is not set." -ForegroundColor Red
    Write-Host "Open 'Developer PowerShell for VS' from the Start menu, then run:"
    Write-Host "  . C:\Users\Michael\Projects\Robotics\scripts\build_slam_toolbox.ps1"
    Write-Host ""
    Write-Host "Or in this window:"
    Write-Host '  . "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64'
    exit 1
}

$VcpkgPrefix = Join-Path $Root "deps\vcpkg\installed\x64-windows"
$SlamSrc = Join-Path $Root "ros2_ws\src\slam_toolbox"
if (-not (Test-Path $SlamSrc)) {
    Write-Host "slam_toolbox not cloned. Run install_slam_toolbox.ps1 first."
    exit 1
}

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

$VcpkgCmake = @()
if (Test-Path $VcpkgPrefix) {
    $VcpkgInclude = Join-Path $VcpkgPrefix "include"
    $VcpkgLib = Join-Path $VcpkgPrefix "lib"
    $VcpkgBin = Join-Path $VcpkgPrefix "bin"
    $PkgConf = Join-Path $VcpkgPrefix "tools\pkgconf\pkgconf.exe"
    $SuiteSparseInclude = Join-Path $VcpkgInclude "suitesparse"

    $env:CMAKE_PREFIX_PATH = "$VcpkgPrefix;$env:CMAKE_PREFIX_PATH"
    $env:Path = "$VcpkgBin;$(Join-Path $VcpkgPrefix 'tools\pkgconf');$env:Path"
    $env:LIB = "$VcpkgLib;$env:LIB"
    $env:G2O_ROOT = $VcpkgPrefix
    $env:SUITE_SPARSE_ROOT = $VcpkgPrefix
    $env:CHOLMODDIR = $SuiteSparseInclude
    if (Test-Path $PkgConf) {
        $env:PKG_CONFIG_EXECUTABLE = $PkgConf
    }

    $VcpkgShare = ($VcpkgPrefix -replace '\\', '/') + "/share"
    $VcpkgCmake = @(
        "-DCSPARSE_INCLUDE_DIR=$($SuiteSparseInclude -replace '\\', '/')",
        "-DCSPARSE_LIBRARY=$($VcpkgLib -replace '\\', '/')/cxsparse.lib",
        "-DCHOLMOD_INCLUDE_DIR=$($SuiteSparseInclude -replace '\\', '/')",
        "-DCHOLMOD_LIBRARY=$($VcpkgLib -replace '\\', '/')/cholmod.lib",
        "-Dgflags_DIR=$VcpkgShare/gflags",
        "-Dglog_DIR=$VcpkgShare/glog",
        "-DCeres_DIR=$VcpkgShare/ceres",
        "-DG2O_ROOT=$($VcpkgPrefix -replace '\\', '/')"
    )
    Write-Host "  vcpkg: $VcpkgPrefix (Ceres, SuiteSparse, TBB, g2o, pkgconf)"
} else {
    Write-Host "  vcpkg: not found - run scripts\install_slam_toolbox.ps1 first"
    exit 1
}

if (Test-Path $VsCmake) {
    $VsCmakeDir = Split-Path $VsCmake
    $env:Path = "$VsCmakeDir;$env:Path"
}

$PyCmake = $PixiPython -replace "\\", "/"
$Eigen3Dir = (Join-Path $PixiEnv "Library\share\eigen3\cmake") -replace '\\', '/'
$CmakeArgs = @(
    "-DCMAKE_BUILD_TYPE=Release",
    "-DPython3_EXECUTABLE=$PyCmake",
    "-DBUILD_TESTING=OFF",
    "-DEigen3_DIR=$Eigen3Dir",
    "-DCMAKE_CXX_FLAGS=/D_USE_MATH_DEFINES"
) + $VcpkgCmake

Write-Host "Building slam_toolbox (first build may take 10-30 min) ..."
colcon build --packages-select slam_toolbox --parallel-workers 1 --cmake-args @CmakeArgs
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

. .\install\setup.ps1
Write-Host ""
Write-Host "slam_toolbox build finished. Verify:"
Write-Host "  ros2 pkg list | Select-String slam_toolbox"
Write-Host ""
Write-Host "Run:"
Write-Host "  . C:\Users\Michael\Projects\Robotics\scripts\run_slam.ps1 -SlamToolbox"
