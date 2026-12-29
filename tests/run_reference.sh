#!/usr/bin/env bash
# Synthetic FCU only. New ROS master and loopback network; never connect to an autopilot.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || exit 1
source devel/setup.bash
export ROS_HOME
ROS_HOME="$(mktemp -d "$PWD/logs/reference_XXXXXX")"
echo "$ROS_HOME"
exec unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash -e <<'SH'
ip link set lo up
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://127.0.0.1:11432 ROS_IP=127.0.0.1
rosmaster --core -p 11432 >"$ROS_HOME/master.log" 2>&1 &
for _ in {1..50}; do
    if ss -ltn | grep -q ':11432 '; then break; fi
    sleep 0.1
done
rosrun uav_ctrl uav_ctrl_node _if_physical:=false _sim_auto_start:=false _geofence/x_max:=0.25 \
    >"$ROS_HOME/controller.log" 2>&1 &
timeout -k 2 22 python3 tests/pose_reference.py
SH
