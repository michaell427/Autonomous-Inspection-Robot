# Clone slam_toolbox (ROS 2) into ros2_ws/src. Build separately: build_slam_toolbox.ps1
$ErrorActionPreference = "Stop"
$Root = "C:\Users\Michael\Projects\Robotics"
$Src = Join-Path $Root "ros2_ws\src\slam_toolbox"
$Vcpkg = Join-Path $Root "deps\vcpkg\vcpkg.exe"
$VcpkgPrefix = Join-Path $Root "deps\vcpkg\installed\x64-windows"

Write-Host "slam_toolbox install (clone + vcpkg deps; build is a separate step)."
Write-Host ""

if (Test-Path $Src) {
    Write-Host "Already cloned: $Src"
} else {
    Write-Host "Cloning slam_toolbox (ros2 branch) ..."
    git clone --depth 1 -b ros2 https://github.com/SteveMacenski/slam_toolbox.git $Src
}

$SlamCmake = Join-Path $Src "CMakeLists.txt"
$SlamCmakeText = Get-Content $SlamCmake -Raw
if ($SlamCmakeText -notmatch 'gflags::gflags_shared') {
    Write-Host "Applying Windows vcpkg gflags patch ..."
    $SlamCmakeText = $SlamCmakeText -replace '(find_package\(OpenMP REQUIRED\)\r?\n)', @'
$1# vcpkg gflags exports gflags::gflags_shared; glog expects gflags::gflags.
set(GFLAGS_USE_TARGET_NAMESPACE ON)
find_package(gflags CONFIG REQUIRED)
if(TARGET gflags::gflags_shared AND NOT TARGET gflags::gflags)
  add_library(gflags::gflags ALIAS gflags::gflags_shared)
endif()

'@
    Set-Content -Path $SlamCmake -Value $SlamCmakeText -NoNewline
}

$KartoCmake = Join-Path $Src "lib\karto_sdk\CMakeLists.txt"
$KartoText = Get-Content $KartoCmake -Raw
if ($KartoText -notmatch 'Eigen3::Eigen') {
    Write-Host "Applying Windows karto_sdk Eigen patch ..."
    $KartoText = $KartoText -replace 'set\(CMAKE_CXX_FLAGS "\$\{CMAKE_CXX_FLAGS\} -ftemplate-backtrace-limit=0"\)', @'
if(NOT MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -ftemplate-backtrace-limit=0")
endif()
'@
    $KartoText = $KartoText -replace 'add_library\(kartoSlamToolbox SHARED src/Karto.cpp src/Mapper.cpp\)', @'
add_library(kartoSlamToolbox SHARED src/Karto.cpp src/Mapper.cpp)
target_compile_definitions(kartoSlamToolbox PRIVATE KARTO_DYNAMIC)
'@
    $KartoText = $KartoText -replace 'target_link_libraries\(kartoSlamToolbox PUBLIC\r?\n  rclcpp::rclcpp\r?\n  rclcpp_lifecycle::rclcpp_lifecycle\r?\n\)\r?\ntarget_link_libraries\(kartoSlamToolbox PUBLIC \$\{Boost_LIBRARIES\} TBB::tbb\)', @'
target_link_libraries(kartoSlamToolbox PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  Eigen3::Eigen
  ${Boost_LIBRARIES}
  TBB::tbb
)
'@
    Set-Content -Path $KartoCmake -Value $KartoText -NoNewline
}

$RvizCpp = Join-Path $Src "rviz_plugin\slam_toolbox_rviz_plugin.cpp"
$RvizText = Get-Content $RvizCpp -Raw
if ($RvizText -match 'tf2_ros/transform_listener\.hpp') {
    Write-Host "Applying Windows tf2_ros header patch ..."
    $RvizText = $RvizText -replace '#include <tf2_ros/transform_listener\.hpp>', '#include <tf2_ros/tf2_ros/transform_listener.h>'
    Set-Content -Path $RvizCpp -Value $RvizText -NoNewline
}

$Tf2RosReplacements = @{
    'tf2_ros/buffer.hpp' = 'tf2_ros/tf2_ros/buffer.h'
    'tf2_ros/transform_broadcaster.hpp' = 'tf2_ros/tf2_ros/transform_broadcaster.h'
    'tf2_ros/transform_listener.hpp' = 'tf2_ros/tf2_ros/transform_listener.h'
    'tf2_ros/message_filter.hpp' = 'tf2_ros/tf2_ros/message_filter.h'
    'tf2_ros/create_timer_ros.hpp' = 'tf2_ros/tf2_ros/create_timer_ros.h'
}
$SlamSources = Get-ChildItem $Src -Recurse -Include *.hpp, *.cpp, *.h -ErrorAction SilentlyContinue
foreach ($file in $SlamSources) {
    $text = Get-Content $file.FullName -Raw
    $new = $text
    foreach ($key in $Tf2RosReplacements.Keys) {
        $new = $new.Replace($key, $Tf2RosReplacements[$key])
    }
    if ($new -ne $text) {
        Write-Host "Applying Windows tf2_ros header patch: $($file.Name)"
        Set-Content -Path $file.FullName -Value $new -NoNewline
    }
}

$CommonHpp = Join-Path $Src "include\slam_toolbox\slam_toolbox_common.hpp"
if (Test-Path $CommonHpp) {
    $CommonText = Get-Content $CommonHpp -Raw
    if ($CommonText -match '#include <sys/resource.h>' -and $CommonText -notmatch '#ifndef _WIN32') {
        Write-Host "Applying Windows sys/resource.h guard patch ..."
        $CommonText = $CommonText -replace '#include <sys/resource.h>', "#ifndef _WIN32`n#include <sys/resource.h>`n#endif"
        Set-Content -Path $CommonHpp -Value $CommonText -NoNewline
    }
}

$CommonCpp = Join-Path $Src "src\slam_toolbox_common.cpp"
if (Test-Path $CommonCpp) {
    $CommonCppText = Get-Content $CommonCpp -Raw
    if ($CommonCppText -match 'getrlimit' -and $CommonCppText -notmatch '#ifndef _WIN32') {
        Write-Host "Applying Windows setrlimit guard patch ..."
        $CommonCppText = $CommonCppText -replace '(RCLCPP_INFO\(get_logger\(\), "Node using stack size %i", \(int\)stack_size\);\r?\n)', @'
$1#ifndef _WIN32
'@
        $CommonCppText = $CommonCppText -replace '(setrlimit\(RLIMIT_STACK, &stack_limit\);\r?\n)(\s+\})', @'
$1#else
      (void)stack_size;
#endif
$2'
        Set-Content -Path $CommonCpp -Value $CommonCppText -NoNewline
    }
}

$MainCmake = Join-Path $Src "CMakeLists.txt"
if (Test-Path $MainCmake) {
    $MainText = Get-Content $MainCmake -Raw
    if ($MainText -match 'target_link_libraries\(ceres_solver_plugin PUBLIC \$\{CERES_LIBRARIES\}' -and $MainText -notmatch 'gflags::gflags') {
        Write-Host "Applying Windows Ceres gflags link patch ..."
        $MainText = $MainText -replace 'target_link_libraries\(ceres_solver_plugin PUBLIC \$\{CERES_LIBRARIES\}\r?\n\s+\$\{Boost_LIBRARIES\}\r?\n\s+kartoSlamToolbox\r?\n\)', @'
target_link_libraries(ceres_solver_plugin PUBLIC
  ${CERES_LIBRARIES}
  ${Boost_LIBRARIES}
  gflags::gflags
  glog::glog
  kartoSlamToolbox
)
'@
        Set-Content -Path $MainCmake -Value $MainText -NoNewline
    }
}

$CeresUtils = Join-Path $Src "solvers\ceres_utils.h"
if (Test-Path $CeresUtils) {
    $CeresText = Get-Content $CeresUtils -Raw
    if ($CeresText -notmatch '#ifndef M_PI') {
        Write-Host "Applying Windows M_PI patch ..."
        $CeresText = $CeresText -replace '(#include <utility>\r?\n)', "`$1`n#ifndef M_PI`n#define M_PI 3.14159265358979323846`n#endif`n"
        Set-Content -Path $CeresUtils -Value $CeresText -NoNewline
    }
}

$TypesH = Join-Path $Src "lib\karto_sdk\include\karto_sdk\Types.h"
$TypesText = Get-Content $TypesH -Raw
if ($TypesText -notmatch 'typedef unsigned int uint') {
    Write-Host "Applying Windows karto uint typedef patch ..."
    $TypesText = $TypesText -replace '(typedef unsigned __int64 kt_int64u;\r?\n\r?\n)(#else)'
    '$1typedef unsigned int uint;`n`n$2'
    $TypesText = $TypesText -replace '(typedef unsigned __int64 kt_int64u;\r?\n\r?\n)(#else)', "`$1typedef unsigned int uint;`n`n`$2"
    Set-Content -Path $TypesH -Value $TypesText -NoNewline
}

if (-not (Test-Path $Vcpkg)) {
    Write-Host "vcpkg not found. Run scripts\install_graphicsmagick.ps1 first (Nav2 deps)."
    exit 1
}

$SlamVcpkgPackages = @(
    "tbb:x64-windows",
    "pkgconf:x64-windows",
    "g2o:x64-windows"
)
$CeresConfig = Join-Path $VcpkgPrefix "share\ceres\CeresConfig.cmake"
if (-not (Test-Path $CeresConfig)) {
    $SlamVcpkgPackages += "ceres[suitesparse]:x64-windows"
}

$Missing = @()
foreach ($pkg in $SlamVcpkgPackages) {
    $name = ($pkg -split ':')[0] -replace '\[.*', ''
    $stamp = Join-Path $VcpkgPrefix "share\$name"
    if ($name -eq "tbb") { $stamp = Join-Path $VcpkgPrefix "share\tbb\TBBConfig.cmake" }
    if ($name -eq "ceres") { $stamp = $CeresConfig }
    if ($name -eq "pkgconf") { $stamp = Join-Path $VcpkgPrefix "tools\pkgconf\pkgconf.exe" }
    if (-not (Test-Path $stamp)) { $Missing += $pkg }
}

if ($Missing.Count -gt 0) {
    Write-Host "Installing slam_toolbox vcpkg deps: $($Missing -join ', ') ..."
    foreach ($pkg in $Missing) {
        if ($pkg -like "ceres*") {
            & $Vcpkg install $pkg --recurse
        } else {
            & $Vcpkg install $pkg
        }
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }
} else {
    Write-Host "vcpkg slam_toolbox deps already installed."
}

Write-Host ""
Write-Host "Next:"
Write-Host "  . C:\Users\Michael\Projects\Robotics\scripts\build_slam_toolbox.ps1"
Write-Host ""
Write-Host "Run SLAM:"
Write-Host "  . C:\Users\Michael\Projects\Robotics\scripts\run_slam.ps1 -SlamToolbox"
Write-Host ""
Write-Host "See docs\slam.md"
