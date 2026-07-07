#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/jazzy/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose

