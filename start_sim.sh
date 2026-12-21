#!/usr/bin/env bash
# Auto start is restricted to the fresh, loopback-only SITL graph below.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
usage() {
    echo "用法: bash start_sim.sh [--gui|--headless] [--view [raw|debug|both]] [--keep-open] [--visible UDLR]"
}
visible=UDLR
gui=false
view=none
keep=false
while (( $# )); do
    case "$1" in
        --visible) [[ "${2:-}" =~ ^[UDLR]{1,4}$ ]] || { usage; exit 2; }; visible="$2"; shift ;;
        --gui) gui=true ;;
        --headless) gui=false ;;
        --view)
            view=debug
            if [[ "${2:-}" =~ ^(raw|debug|both)$ ]]; then view="$2"; shift; fi ;;
        --keep-open) keep=true ;;
        --help|-h) usage; exit 0 ;;
        *) usage; exit 2 ;;
    esac
    shift
done
if [[ ! -r devel/setup.bash ]]; then echo '请先运行 bash build.sh' >&2; exit 1; fi
if [[ -z "${DISPLAY:-}" ]]; then
    echo 'Gazebo 下视相机需要有效的 X/GLX 显示，请启用 WSLg，或从 xvfb-run -a 启动。' >&2
    exit 2
fi
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || { echo '项目正在编译' >&2; exit 1; }
exec 9>logs/sitl.lock
flock -n 9 || { echo '此目录的仿真仍在运行' >&2; exit 1; }
run="$(mktemp -d "$PWD/logs/sitl_$(date +%Y%m%d_%H%M%S)_XXXX")"
echo "[SITL] $run"
exec unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child \
    bash scripts/sim_session.sh "$run" "$visible" "$gui" "$view" "$keep"
