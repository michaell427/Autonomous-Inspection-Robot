# Clone navigation2 (kilted) into ros2_ws/src if missing.
$ErrorActionPreference = "Stop"
$Root = "C:\Users\Michael\Projects\Robotics"
$Src = Join-Path $Root "ros2_ws\src\navigation2"

Write-Host "Nav2 install (source clone only; build is a separate step)."
Write-Host ""

if (Test-Path $Src) {
    Write-Host "Already cloned: $Src"
} else {
    Write-Host "Cloning navigation2 (kilted branch) ..."
    git clone --depth 1 -b kilted https://github.com/ros-navigation/navigation2.git $Src
}

$GeoInfo = Join-Path $Root "ros2_ws\src\geographic_info"
if (Test-Path $GeoInfo) {
    Write-Host "Already cloned: $GeoInfo"
} else {
    Write-Host "Cloning geographic_info tag 1.0.6 (Nav2 dependency, not in Windows binary) ..."
    git clone --depth 1 --branch 1.0.6 https://github.com/ros-geographic-info/geographic_info.git $GeoInfo
}

$BondCore = Join-Path $Root "ros2_ws\src\bond_core"
if (Test-Path $BondCore) {
    Write-Host "Already cloned: $BondCore"
} else {
    Write-Host "Cloning bond_core (kilted; Nav2 dependency, not in Windows binary) ..."
    git clone --depth 1 -b kilted https://github.com/ros/bond_core.git $BondCore
}

$Angles = Join-Path $Root "ros2_ws\src\angles"
if (Test-Path $Angles) {
    Write-Host "Already cloned: $Angles"
} else {
    Write-Host "Cloning angles (ros2; Nav2 dependency, not in Windows binary) ..."
    git clone --depth 1 -b ros2 https://github.com/ros/angles.git $Angles
}

$Diagnostics = Join-Path $Root "ros2_ws\src\diagnostics"
if (Test-Path $Diagnostics) {
    Write-Host "Already cloned: $Diagnostics"
} else {
    Write-Host "Cloning diagnostics (ros2-kilted; Nav2 dependency, not in Windows binary) ..."
    git clone --depth 1 -b ros2-kilted https://github.com/ros/diagnostics.git $Diagnostics
}

$BtCpp = Join-Path $Root "ros2_ws\src\BehaviorTree.CPP"
if (Test-Path $BtCpp) {
    Write-Host "Already cloned: $BtCpp"
} else {
    Write-Host "Cloning BehaviorTree.CPP tag 4.9.0 (Nav2 dependency, not in Windows binary) ..."
    git clone --depth 1 --branch 4.9.0 https://github.com/BehaviorTree/BehaviorTree.CPP.git $BtCpp
}

$RobotLocalization = Join-Path $Root "ros2_ws\src\robot_localization"
if (Test-Path $RobotLocalization) {
    Write-Host "Already cloned: $RobotLocalization"
} else {
    Write-Host "Cloning robot_localization (kilted-devel; not in Windows binary) ..."
    git clone --depth 1 -b kilted-devel https://github.com/cra-ros-pkg/robot_localization.git $RobotLocalization
}

$VisionOpencv = Join-Path $Root "ros2_ws\src\vision_opencv"
if (Test-Path $VisionOpencv) {
    Write-Host "Already cloned: $VisionOpencv"
} else {
    Write-Host "Cloning vision_opencv (rolling; cv_bridge not in Windows binary) ..."
    git clone --depth 1 -b rolling https://github.com/ros-perception/vision_opencv.git $VisionOpencv
}

Write-Host ""
Write-Host "Next: VS 2026 Developer PowerShell, then:"
Write-Host "  . C:\Users\Michael\Projects\Robotics\scripts\build_nav2.ps1"
Write-Host ""
Write-Host "Requires Visual Studio C++ build tools. See docs\nav2_windows.md"
