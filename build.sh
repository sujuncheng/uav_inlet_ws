#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
mkdir -p logs
exec 8>logs/build.lock
flock -n 8 || { echo "正在构建或运行任务、测试，请稍后再编译" >&2; exit 1; }
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
base="${UAV_BASE_WS:-$HOME/uav_base_ws}"
if [[ ! -r "$base/devel/setup.bash" ]]; then
  echo "需先构建底座，或设置 UAV_BASE_WS 指向已构建的 uav_base_ws" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$base/devel/setup.bash" --extend
python3 -c 'from uav_client import validate_mission'
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 "$@"
