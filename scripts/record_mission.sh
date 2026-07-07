#!/usr/bin/env bash
set -euo pipefail

mkdir -p logs/rosbags
ros2 bag record -o logs/rosbags/mission /mission/state /mission/status /docking/state /manipulation/tote_state

