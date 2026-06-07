# Echo Gazebo transport topics (run in a second terminal while sim runs).
#   . C:\Users\Michael\Projects\Robotics\scripts\gz_listen.ps1 -Topic /model/inspection_robot/odometry

param(
    [string]$Topic = "/model/inspection_robot/odometry"
)

$root = "C:\Users\Michael\Projects\Robotics\gazebo\.pixi\envs\default"
$gz = Join-Path $root "Library\bin\gz.bat"
$env:PATH = "$root\Library\bin;$root\bin;$env:PATH"

Write-Host "Listening to $Topic (Ctrl+C to stop) ..."
& $gz topic -e -t $Topic
