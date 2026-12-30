#!/usr/bin/env bash
# Shared startup for the two hardware entry points. Keep paths relative to the caller.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mode="$1"
shift
case "$mode" in physical|vision) ;; *) exit 2 ;; esac
entry=(python3 -u "$root/tools/launch_inlet.py" "$mode" "$@")
for option in "$@"; do
    case "$option" in
        --help|-h) exec "${entry[@]}" ;;
        --check|--photo|--photo=*)
            if [[ "$mode" == physical ]]; then
                # Only the base waypoint validator imports ROS. No master or build needed.
                # shellcheck disable=SC1091
                source /opt/ros/noetic/setup.bash
                export PYTHONPATH="${UAV_BASE_WS:-$HOME/uav_base_ws}/src/uav_client/src:${PYTHONPATH:-}"
            fi
            exec "${entry[@]}" ;;
    esac
done

[[ -r "$root/devel/setup.bash" ]] || { echo "请先运行 bash build.sh" >&2; exit 1; }
mkdir -p "$root/logs"
exec 8>"$root/logs/build.lock"
flock -sn 8 || { echo "项目正在编译" >&2; exit 1; }
exec 9>"$root/logs/camera.lock"
flock -n 9 || { echo "相机已被本工作空间的实机任务或视觉测试占用" >&2; exit 1; }
if [[ "$mode" == physical ]]; then
    exec 7>"$root/logs/mission.lock"
    flock -n 7 || { echo "此目录已有任务正在运行" >&2; exit 1; }
fi
# shellcheck disable=SC1090
source "$root/devel/setup.bash"
export PYTHONUNBUFFERED=1
exec "${entry[@]}"
