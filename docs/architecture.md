# Architecture

`dock_to_workcell` is organized as a ROS 2 workspace with one package per integration boundary. The Phase 1 path focuses on proving end-to-end orchestration before adding perception and fault injection depth.

## Runtime Flow

1. `task_orchestrator` starts a tote-delivery mission.
2. The orchestrator sends a Nav2 `NavigateToPose` goal, or uses the configured mock navigation fallback if Nav2 is not available.
3. At each station it calls the `Dock` action.
4. It calls the `ManipulateTote` action to pick or place the tote.
5. It publishes state/status and writes mission events as JSON Lines.

## Replaceable Interfaces

- Docking is hidden behind `dock_to_workcell_interfaces/action/Dock`.
- Manipulation is hidden behind `dock_to_workcell_interfaces/action/ManipulateTote`.
- Health is exposed through `dock_to_workcell_interfaces/srv/GetSystemHealth`.

These interfaces are intentionally controller-agnostic so Gazebo simulation can later be replaced with a physical AMR base, real station perception, and a manipulator controller.

