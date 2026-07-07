#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch dock_to_workcell_bringup demo_normal.launch.py

