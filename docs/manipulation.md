# Manipulation (Part 5)

Windows interim: scripted arm joint trajectories instead of MoveIt 2 (MoveIt not in Kilted Windows zip).

## Node: `arm_manipulator`

Runs with the sim (`run_sim.ps1`). Publishes `/joint_states` at rest and animates a reach-flip-retract sequence when the mission requests a switch flip.

| Topic | Type | Direction |
|-------|------|-----------|
| `/manipulation/flip_switch` | `std_msgs/Int32` | mission -> arm |
| `/manipulation/flip_done` | `std_msgs/Bool` | arm -> mission |
| `/joint_states` | `sensor_msgs/JointState` | arm -> RViz / TF |

Trajectory: home -> reach panel -> wrist flip -> retract home (~8 s).

## Run

```powershell
# Terminal 1 (includes arm_manipulator)
. C:\Users\Michael\Projects\Robotics\scripts\run_sim.ps1

# Terminal 2
. C:\Users\Michael\Projects\Robotics\scripts\run_mission.ps1
```

On anomaly bays (2 and 5) you should see:

```text
Switch flip started for bay 2
Switch flip complete for bay 2
Bay 2 switch flipped (arm trajectory).
```

Manual test:

```powershell
ros2 topic pub /manipulation/flip_switch std_msgs/msg/Int32 "{data: 2}" --once
ros2 topic echo /manipulation/flip_done --once
```

## Upgrade path

Replace `arm_manipulator` internals with MoveIt 2 `move_group` when available on Windows. Keep `/manipulation/flip_switch` and `/manipulation/flip_done` so `mission_controller` stays unchanged.
