#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
  --sim) unset ROS_HOSTNAME; export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1 ;;
  --physical) ;;
  *) echo "用法: bash start_mission.sh --sim|--physical [waypoints.yaml] [mission.yaml]" >&2; exit 2 ;;
esac
if (( $# > 3 )); then echo "参数过多" >&2; exit 2; fi
args=("$1")
if [[ -n "${2:-}" ]]; then args+=(--waypoints "$2"); fi
if [[ -n "${3:-}" ]]; then args+=(--config "$3"); fi
mkdir -p "$root/logs"
exec 8>"$root/logs/build.lock"
flock -sn 8 || { echo "项目正在编译" >&2; exit 1; }
exec 7>"$root/logs/mission.lock"
flock -n 7 || { echo "此目录已有任务正在运行" >&2; exit 1; }
# shellcheck disable=SC1090
source "$root/devel/setup.bash"
exec rosrun inlet_mission inlet_task.py "${args[@]}"
