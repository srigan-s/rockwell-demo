#!/usr/bin/env bash
set -euo pipefail

ros2 bag play "${1:-logs/rosbags/mission}"

