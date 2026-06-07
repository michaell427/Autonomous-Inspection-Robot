# Publish a one-shot velocity command to the robot in Gazebo (run while sim is up).
#   . C:\Users\Michael\Projects\Robotics\scripts\setup_gazebo.ps1
#   . C:\Users\Michael\Projects\Robotics\scripts\gz_cmd_vel.ps1 -LinearX 0.3

param(
    [double]$LinearX = 0.2,
    [double]$AngularZ = 0.0
)

$root = "C:\Users\Michael\Projects\Robotics\gazebo\.pixi\envs\default"
$gz = Join-Path $root "Library\bin\gz.bat"
if (-not (Test-Path $gz)) {
    Write-Error "Gazebo not installed. Run install_gazebo.ps1"
    return
}

$env:PATH = "$root\Library\bin;$root\bin;$env:PATH"
$topic = "/model/inspection_robot/cmd_vel"
$payload = "linear: {x: $LinearX}, angular: {z: $AngularZ}"

Write-Host "Publishing to $topic : $payload"
& $gz topic -t $topic -m gz.msgs.Twist -p $payload
