# Block until Nav2 stack looks ready. Each ros2 call has a short timeout (CLI can hang on Windows).
param([int]$TimeoutSec = 45)

$ErrorActionPreference = "Continue"
. (Join-Path $PSScriptRoot "ros_ws.ps1")

function Invoke-Ros2Timed {
    param(
        [string[]]$Args,
        [int]$TimeoutSec = 6
    )
    $ros2 = (Get-Command ros2 -ErrorAction Stop).Source
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $ros2
    $psi.Arguments = ($Args | ForEach-Object {
            if ($_ -match '\s') { """$_""" } else { $_ }
        }) -join ' '
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true
    $p = [System.Diagnostics.Process]::Start($psi)
    if (-not $p.WaitForExit($TimeoutSec * 1000)) {
        try { $p.Kill() } catch { }
        return $null
    }
    return ($p.StandardOutput.ReadToEnd() + $p.StandardError.ReadToEnd())
}

Write-Host ""
Write-Host "Waiting for Nav2 (/map + navigate_to_pose), up to ${TimeoutSec}s ..."
Write-Host "  (Or skip wait: run_nav2_rviz.ps1 -NoWait)"
$deadline = (Get-Date).AddSeconds($TimeoutSec)
while ((Get-Date) -lt $deadline) {
    $mapOut = Invoke-Ros2Timed @('topic', 'info', '/map') 6
    if ($null -eq $mapOut) {
        Write-Host "  /map check timed out, retrying..."
        Start-Sleep -Seconds 2
        continue
    }
    if ($mapOut -notmatch 'Publisher count: [1-9]') {
        Write-Host "  /map not publishing yet..."
        Start-Sleep -Seconds 2
        continue
    }

    $actions = Invoke-Ros2Timed @('action', 'list') 8
    if ($null -eq $actions) {
        Write-Host "  action list timed out, retrying..."
        Start-Sleep -Seconds 2
        continue
    }
    if ($actions -notmatch 'navigate_to_pose') {
        Write-Host "  navigate_to_pose not available yet..."
        Start-Sleep -Seconds 2
        continue
    }

    Write-Host "Nav2 stack ready."
    return $true
}

Write-Host "Nav2 wait timed out after ${TimeoutSec}s." -ForegroundColor Yellow
return $false
