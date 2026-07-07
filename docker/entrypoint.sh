#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
source /workspace/dock_to_workcell/install/setup.bash
exec "$@"

