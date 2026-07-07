# Two-Minute Interview Walkthrough

## Opening

This project demonstrates an industrial tote-delivery workflow rather than a basic navigation demo. The robot starts at home, navigates to inventory, docks to a marked station, simulates a tote pick, travels to an assembly workcell, docks again, and places the tote.

## Normal Mission

Start the demo:

```bash
ros2 launch dock_to_workcell_bringup demo_normal.launch.py
```

Point out the mission state topic, Nav2 path when available, docking action state, manipulation progress, and the event log under `logs/`.

## Fault Recovery Preview

The fault-recovery launch is scaffolded for Phase 2:

```bash
ros2 launch dock_to_workcell_bringup demo_fault_recovery.launch.py
```

The intended behavior is to inject a dynamic obstacle in the main aisle, observe Nav2 replanning or a handled navigation failure, then show retry/recovery state transitions.

## Close

The important design choice is that docking, manipulation, health, telemetry, and navigation are separated by ROS interfaces. That makes the demo ready to evolve from a Gazebo MVP into hardware-facing integration work.

