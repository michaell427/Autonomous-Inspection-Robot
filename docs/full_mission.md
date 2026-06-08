# Full mission + metrics (Steps 9–10)

## Option A — one script (easiest)

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_full_mission.ps1
```

This will:

1. `stop_all`
2. Open **sim in a new PowerShell window**
3. Wait for `/odom`
4. Run mission (gauge + QR + arm flip + log) in **this** window
5. Print metrics and save `ros2_ws/logs/mission_report.txt`

When done, close sim with:

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\stop_all.ps1
```

## Option B — manual two terminals (same as before)

**Terminal 1:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

**Terminal 2:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_mission.ps1
```

**Terminal 3 (after mission completes):**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\report_mission.ps1
```

## Metrics report

Reads the **latest completed** run in `mission.log` and compares gauge readings to ground truth from `bays.yaml`.

Output example:

```text
Mission time: 136 s
Bays inspected: 6/6
Patrol success: 100%
QR detections: 6/6 (100%)
Switch flips: 2/2 (100%)
Gauge accuracy ...
```

Report file: `ros2_ws/logs/mission_report.txt` (gitignored with other logs).

## Demo video (3–5 min)

1. Run `run_full_mission.ps1` or the two-terminal flow.
2. Record the screen showing:
   - Sim window starting
   - Mission terminal (bay scans, anomalies, switch flips)
   - Optional: `Get-Content ros2_ws\logs\mission.log -Wait` in a third pane
3. End on `Mission complete` and the metrics table from `report_mission.ps1`.
4. Save as MP4 and link from README or submit separately.

## Git commit (when ready)

```powershell
cd C:\Users\Michael\Projects\Robotics
git status
git add .
git commit -m "Add mission, perception, manipulation, metrics, and full-mission script"
git push
```

Do not commit `ros2_ws/logs/`, maps, or build artifacts (already in `.gitignore`).
