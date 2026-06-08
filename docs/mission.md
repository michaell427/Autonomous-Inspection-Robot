# Mission controller (bay inspection)

State machine that patrols each equipment bay, requests gauge readings from `gauge_perception`, confirms bay ID via `qr_perception`, handles anomalies, and writes `ros2_ws/logs/mission.log`.

See [perception.md](perception.md) for gauge/QR nodes (sim-based on Windows; camera later).

## States

```text
PATROL (drive to bay) -> SCAN_BAY -> gauge OK?
  YES -> next bay
  NO  -> APPROACH_PANEL -> MANIPULATE_SWITCH (stub) -> log -> next bay
-> drive to exit (x=22) -> MISSION_COMPLETE
```

Stub PSI: normal bays 45 PSI, anomalous bays 82 PSI (bays 2 and 5 per `bays.yaml`).

## Run

**Terminal 1:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1
```

**Terminal 2:**

```powershell
. C:\Users\Michael\Projects\Robotics\scripts\run_mission.ps1
```

**Optional - watch log live:**

```powershell
Get-Content C:\Users\Michael\Projects\Robotics\ros2_ws\logs\mission.log -Wait
```

Do **not** run `run_patrol.ps1` at the same time (both publish `/cmd_vel`).

## Log example

```text
[2026-06-07 12:00:00 UTC] Mission started (stub gauge perception; real camera later).
[2026-06-07 12:00:15 UTC] Arrived bay 1 (x=3.0) - scanning.
[2026-06-07 12:00:17 UTC] Bay 1 gauge read: 45 PSI (threshold 60)
[2026-06-07 12:00:17 UTC] Bay 1 gauge OK - continue patrol.
...
[2026-06-07 12:01:30 UTC] Bay 2 gauge NOT OK - navigating to panel.
[2026-06-07 12:01:34 UTC] Bay 2 switch flipped (arm trajectory).
```
