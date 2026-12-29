#!/usr/bin/env bash
# No Catkin build or ROS environment is required for initial setup.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec python3 src/inlet_vision/src/inlet_vision/config_paths.py "$@"
