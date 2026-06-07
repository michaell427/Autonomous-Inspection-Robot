# Kill leftover Gazebo / Ruby processes (Windows often keeps them after Ctrl+C).
#   . C:\Users\Michael\Projects\Robotics\scripts\stop_gazebo.ps1

$names = @("ruby", "rubyw", "gz", "ign")
foreach ($n in $names) {
    taskkill /F /IM "$n.exe" /T 2>$null | Out-Null
}

# gz.bat spawns children; also stop by window title if needed
Get-Process -ErrorAction SilentlyContinue |
    Where-Object { $_.ProcessName -match "^(ruby|gz)" } |
    Stop-Process -Force -ErrorAction SilentlyContinue

Start-Sleep -Seconds 1
Write-Host "Stopped leftover Gazebo/Ruby processes (if any were running)."
