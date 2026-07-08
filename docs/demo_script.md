# Two-Minute Interview Walkthrough

## Opening

This project demonstrates an industrial mobile-manipulation workflow in a factory scene. The default Gazebo demo is intentionally scripted and interview-safe: the arm drops a yellow payload into the nearby raised blue box, the robot follows the yellow path, and the arm repeats the drop into the raised workcell box.

## Normal Mission

Start the demo:

```bash
ros2 launch dock_to_workcell_bringup demo_normal.launch.py
```

Point out the factory workcell, route markings, Rockwell Automation sign, the first raised-box drop, the mobile base following the yellow route, and the second drop into the raised workcell box. The default launch uses a lightweight scripted path so the visual demo does not depend on Nav2 being installed.

## Fault Recovery Preview

The fault-recovery launch is scaffolded for Phase 2:

```bash
ros2 launch dock_to_workcell_bringup demo_fault_recovery.launch.py
```

The intended behavior is to inject a dynamic obstacle in the main aisle, observe Nav2 replanning or a handled navigation failure, then show retry/recovery state transitions.

## Close

The important design choice is that docking, manipulation, health, telemetry, and navigation are separated by ROS interfaces. That makes the demo ready to evolve from a Gazebo MVP into hardware-facing integration work.

