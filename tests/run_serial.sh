#!/usr/bin/env bash
# No serial device argument: only a throwaway pseudo-terminal inside a fresh ROS graph.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || { echo "请在编译结束后再运行串口测试" >&2; exit 1; }
# shellcheck disable=SC1091
source devel/setup.bash
# An optional, unprivileged test-only extract. Never used by the flight launchers.
if [[ -z "${ROSSERIAL_PREFIX:-}" && -f "$HOME/.cache/uav_inlet_ws/test-deps/opt/ros/noetic/.catkin" ]] &&
   ! rospack find rosserial_python >/dev/null 2>&1; then
    ROSSERIAL_PREFIX="$HOME/.cache/uav_inlet_ws/test-deps/opt/ros/noetic"
fi
if [[ -n "${ROSSERIAL_PREFIX:-}" ]]; then
    export CMAKE_PREFIX_PATH="$ROSSERIAL_PREFIX:$CMAKE_PREFIX_PATH"
    export ROS_PACKAGE_PATH="$ROSSERIAL_PREFIX/share:$ROS_PACKAGE_PATH"
    export PYTHONPATH="$ROSSERIAL_PREFIX/lib/python3/dist-packages:$PYTHONPATH"
fi
python3 -c 'import serial, rosserial_msgs.msg' || {
    echo '请安装 ros-noetic-rosserial-python 和 python3-serial，或参阅 docs/validation.md' >&2
    exit 1
}
ROS_HOME="$(mktemp -d "$PWD/logs/serial_XXXXXX")"
export ROS_HOME
exec unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash -e <<'SH'
ip link set lo up
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://127.0.0.1:11431 ROS_IP=127.0.0.1
rosmaster --core -p 11431 >"$ROS_HOME/master.log" 2>&1 &
master=$!
trap 'kill -TERM "$master" 2>/dev/null || true' EXIT
for _ in {1..40}; do
    if ss -ltn | grep -q ':11431 '; then break; fi
    sleep 0.1
done
timeout 25 python3 tests/serial_loopback.py
SH
