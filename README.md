# dock_to_workcell

Production-style ROS 2 portfolio project for an industrial mobile-manipulation workflow: an autonomous robot delivers a tote from inventory to an assembly workcell, docks at each station, simulates pick/place operations, and records mission state.

This repository is being built in phases. Phase 1 provides a working vertical slice: workspace structure, custom interfaces, a factory world, a lightweight robot description, mock docking/manipulation action servers, and a C++ task orchestrator wired through launch files.

## Why It Matters

Industrial robotics integration is less about a single algorithm and more about reliable coordination between navigation, docking, tooling, telemetry, health, and operator-visible recovery behavior. This project is shaped like an integration platform so individual subsystems can later be swapped for real AMR, camera, docking, and manipulator controllers.

## Architecture

```mermaid
flowchart LR
  O[task_orchestrator<br/>C++ state machine] -->|NavigateToPose| N[Nav2]
  O -->|Dock action| D[docking_controller<br/>C++]
  O -->|ManipulateTote action| M[manipulation_interface<br/>Python]
  D -->|cmd_vel| B[robot base]
  P[perception_pipeline<br/>Phase 3] -->|station pose| D
  H[health_monitor<br/>Phase 2] --> O
  F[fault_injector<br/>Phase 2] --> N
  O --> T[telemetry_logger<br/>Phase 2]
  G[Gazebo Harmonic] <--> R[ros_gz_bridge]
  R --> V[RViz2]
```

## Components

| Component | Language | Phase 1 status | Role |
| --- | --- | --- | --- |
| `dock_to_workcell_interfaces` | ROS IDL | Implemented | Dock/manipulation actions and health service |
| `task_orchestrator` | C++ | Implemented | Mission state machine and action coordination |
| `docking_controller` | C++ | Mock implemented | Dock action server with configurable simulated result |
| `manipulation_interface` | Python | Implemented | Simulated tote pick/place action server |
| `dock_to_workcell_bringup` | Python launch | Implemented | Simulation, demo, and RViz launch entrypoints |
| `perception_pipeline` | Python | Scaffolded | AprilTag/ArUco detection and fallback pose publishing |
| `health_monitor` | Python | Scaffolded | Health service, stale-topic detection, RViz markers |
| `fault_injector` | Python | Scaffolded | Dynamic obstacle, camera dropout, manipulation faults |
| `telemetry_logger` | Python | Scaffolded | Mission JSON and readable summaries |

## ROS Graph Overview

Phase 1 publishes:

- `/mission/state` and `/mission/status`
- `/docking/state`, `/docking/error`, `/docking/target_pose`
- `/manipulation/tote_state`, `/manipulation/operation_status`, `/manipulation/tote_marker`
- `/robot_description`, `/clock`, `/cmd_vel`, `/odom`, `/scan`, and camera topics through Gazebo/ROS bridges where available

Phase 2 and Phase 3 will add health, telemetry, faults, and real/fallback marker perception.

## Quick Start

Native Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic:

```bash
cd /mnt/c/Users/sriga/rockwell-demo
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch dock_to_workcell_bringup demo_normal.launch.py
```

The default `demo_normal.launch.py` view is the interview demo: Gazebo loads the factory workcell, the arm drops a small yellow payload into the nearby raised blue box, the robot follows the yellow route, and the arm repeats the same lift/open/drop motion into the raised workcell box.

Headless simulation:

```bash
ros2 launch dock_to_workcell_bringup simulation.launch.py headless:=true
```

RViz:

```bash
ros2 launch dock_to_workcell_bringup rviz.launch.py
```

## Docker

An initial Docker workflow is included; Phase 2 will harden it with CI and fault-recovery test runs.

```bash
docker compose build
docker compose run --rm demo
docker compose run --rm fault-demo
```

The Docker demo services run headless with mock navigation enabled (`start_nav2:=false`) so the mission state machine, docking, manipulation, and telemetry flow can complete reproducibly without depending on GUI/Gazebo/Nav2 timing. Use the `sim` service, or pass `start_nav2:=true` to a launch command inside a ROS 2 environment, when validating the full Nav2 integration path.

GUI rendering is environment-dependent. Gazebo/RViz GUI is easiest from a native Ubuntu or WSL environment; Docker will primarily prove reproducible headless deployment.

## Demo Modes

| Demo | Command | Status |
| --- | --- | --- |
| Interview two-drop demo | `ros2 launch dock_to_workcell_bringup demo_normal.launch.py` | First raised-box drop, yellow-path drive, and workcell raised-box drop-off |
| Arm-only fallback | `ros2 launch dock_to_workcell_bringup demo_normal.launch.py scripted_two_drop_demo:=false simple_demo:=true simple_dropoff_demo:=true drive_path_demo:=false` | Stationary arm lift, open, and box drop-off loop |
| Full orchestrator visual | `ros2 launch dock_to_workcell_bringup demo_normal.launch.py scripted_two_drop_demo:=false simple_demo:=false simple_dropoff_demo:=false drive_path_demo:=true` | Original orchestrator-driven mission path |
| Dynamic-obstacle recovery | `ros2 launch dock_to_workcell_bringup demo_fault_recovery.launch.py` | Phase 2 target |
| Camera-dropout safety | Planned launch/config toggle | Phase 3 target |
| Manipulation retry | Configurable action-server parameter | Phase 1 hook, Phase 2 telemetry |

## Metrics Recorded

The orchestrator writes JSON Lines events under `logs/YYYY-MM-DD/mission_<timestamp>.jsonl`. Full summary generation, health events, injected fault timelines, and "measured after running the demo" metrics are Phase 2 scope.

## Fault Recovery

| Failure | Detection | Response | Operator-visible result |
| --- | --- | --- | --- |
| Navigation blocked | Nav2 action failure or timeout | Retry once, then recovery state | `/mission/status` reports retry/recovery |
| Docking error | Dock action result failure | Retry once, then safe failure | `/mission/status` reports station and error |
| Manipulation error | ManipulateTote action failure | Retry once, then intervention required | `/manipulation/operation_status` and mission status |
| Camera dropout | Stale perception topic | Stop docking command | Phase 3 |

## Limitations And Future Work

- Replace mock docking with AprilTag/ArUco-driven proportional control.
- Add full health monitor and telemetry summary files.
- Add dynamic obstacle and camera dropout fault injection.
- Add Docker Compose deployment and GitHub Actions CI.
- Add MoveIt 2 or a real manipulator controller behind the existing action interface.
- Validate against recorded rosbag regression data.
- Extend to fleet coordination and actual AMR deployment.
