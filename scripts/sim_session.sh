#!/usr/bin/env bash
set -eo pipefail
[[ $$ == 1 && $# == 5 ]] || { echo '请从 start_sim.sh 启动隔离仿真' >&2; exit 2; }
# The outer unshare process owns the session lock. Do not leak it to Gazebo / rqt
# children that may still be closing after Ctrl+C has stopped the namespace owner.
exec 9>&- 7>&-
ip link set lo up
[[ "$(ip -o link show | wc -l)" == 1 ]] || exit 1
run="$1"
visible="$2"
gui="$3"
view="$4"
keep="$5"
model="${INLET_SIM_MODEL:-iris_vision}"
[[ "$model" == iris || "$model" == iris_vision ]] || exit 2
fault="${INLET_SIM_FAULT:-none}"
[[ "$fault" == none || "$fault" == lost || "$fault" == blink || "$fault" == edge || "$fault" == no_ack || "$fault" == offboard ]] || exit 2
px4="${PX4_ROOT:-$HOME/PX4-Autopilot}"
# shellcheck disable=SC1091
source devel/setup.bash
# shellcheck disable=SC1090
source "$px4/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$px4" "$px4/build/px4_sitl_default" >/dev/null
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$px4:$px4/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
classic="$px4/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
scene_args=()
if [[ "$fault" == edge ]]; then scene_args+=(--edge); fi
if [[ "$fault" == offboard ]]; then scene_args+=(--test-offboard); fi
auto="$(python3 scripts/scene.py "$run" "$classic/models" "$model" "$visible" "${scene_args[@]}")"
case "$auto" in
    true) defer=false ;;
    false) defer=true ;;
    *) echo "[SITL] 无效的 sim_auto_start" >&2; exit 2 ;;
esac
export GAZEBO_MODEL_PATH="$run/models:$GAZEBO_MODEL_PATH"
unset ROS_HOSTNAME
unset http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
if [[ "$view" != none ]] && ! command -v rqt_image_view >/dev/null; then
    echo '请先安装 ros-noetic-rqt-image-view' >&2
    exit 2
fi
export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11355 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
export ROS_HOME=/tmp/inlet_ros ROS_LOG_DIR="$run/ros/log" OPENBLAS_NUM_THREADS=1 PYTHONUNBUFFERED=1
# Keep PX4 sockets and parameter files away from other SITL sessions.
# Preserve only the local display socket across the private /tmp mount (WSLg or Xvfb).
mkdir -p "$run/x11"
mount --bind /tmp/.X11-unix "$run/x11"
if [[ "${XAUTHORITY:-}" == /tmp/* && -r "$XAUTHORITY" ]]; then exec 6<"$XAUTHORITY"; fi
mount -t tmpfs -o mode=1777 tmpfs /tmp
if [[ -r /proc/self/fd/6 && "${XAUTHORITY:-}" == /tmp/* ]]; then
    export XAUTHORITY=/tmp/inlet.xauth
    (umask 077; cat <&6 >"$XAUTHORITY")
    exec 6<&-
fi
mkdir -p /tmp/.X11-unix "$ROS_HOME" "$ROS_LOG_DIR" /tmp/inlet_config
mount --bind "$run/x11" /tmp/.X11-unix
export XDG_CONFIG_HOME=/tmp/inlet_config XDG_CACHE_HOME=/tmp/inlet_cache GAZEBO_LOG_PATH=/tmp/gazebo_logs
if command -v xdpyinfo >/dev/null; then
    xdpyinfo >/dev/null || { echo 'X/GLX 显示不可访问' >&2; exit 2; }
fi
viewers=()
master="" launch="" control="" rosout=""
cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM HUP
    for app in "${viewers[@]}"; do kill -TERM "$app" 2>/dev/null || true; done
    if [[ -n "$control" ]]; then kill -INT "$control" 2>/dev/null || true; fi
    if [[ -n "$launch" ]]; then
        kill -INT "$launch" 2>/dev/null || true
        timeout 12 tail --pid="$launch" -f /dev/null >/dev/null 2>&1 || true
    fi
    if [[ -n "$rosout" ]]; then kill -TERM "$rosout" 2>/dev/null || true; fi
    if [[ -n "$master" ]]; then kill -TERM "$master" 2>/dev/null || true; fi
    if [[ "${INLET_KEEP_ULOG:-0}" == 1 && -d "$ROS_HOME/log" ]]; then
        find "$ROS_HOME/log" -type f -name '*.ulg' -exec cp -t "$run" -- {} +
    fi
    if (( rc )); then tail -30 "$run/platform.log" 2>/dev/null || true; fi
    echo "[SITL] exit=$rc  $run"
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
rosmaster --core -p 11321 >"$run/master.log" 2>&1 &
master=$!
for _ in {1..50}; do
    if ss -ltn | grep -q ':11321 '; then break; fi
    sleep 0.1
done
timeout 5 rosparam list >/dev/null
rosrun rosout rosout __name:=rosout >"$run/rosout.log" 2>&1 &
rosout=$!
roslaunch --sigint-timeout=4 --sigterm-timeout=2 inlet_bringup sitl.launch \
    result:="$run/result.json" visible:="$visible" model:="$model" gui:="$gui" \
    simulation:="$run/simulation.yaml" board:="$run/board.yaml" \
    world:="$run/station.world" sdf:="$run/iris_downward_depth_camera.sdf" mount:="$(cat "$run/mount.txt")" \
    auto_start:="$auto" defer_control:="$defer" fault:="$fault" >"$run/platform.log" 2>&1 &
launch=$!
# The simulated station is a subscriber. Require the actual camera plugin as sole publisher.
camera_args=()
if [[ "$defer" == true ]]; then camera_args+=(--before-control); fi
if ! python3 scripts/check_camera.py "$run" "$launch" "${camera_args[@]}"; then
    echo "[SITL] Gazebo RGB 或相机标定检查失败。请检查 $run/platform.log" >&2
    exit 1
fi
show_image() {
    python3 scripts/viewer.py "$1" "$2" "$view" >"$run/rqt_$2.log" 2>&1 &
    viewers+=("$!")
}
if [[ "$view" == raw || "$view" == both ]]; then show_image /iris/camera/rgb/image_raw raw; fi
if [[ "$view" == debug || "$view" == both ]]; then show_image /inlet/debug_image debug; fi
if [[ "$defer" == true ]]; then
    # No controller, arming, or mission timeout while the operator prepares the recording.
    python3 scripts/wait_for_start.py "$launch"
    roslaunch --sigint-timeout=4 --sigterm-timeout=2 inlet_bringup sitl_controller.launch \
        auto_start:=true >"$run/control.log" 2>&1 &
    control=$!
    python3 scripts/check_camera.py "$run" "$control"
fi
timeout -k 3 180 rosrun inlet_mission inlet_task.py --sim \
    --waypoints "$run/waypoints.yaml" --config "$run/mission.yaml" 2>&1 | tee "$run/mission.log"
python3 tests/check_sitl.py "$run/result.json"
if [[ "$keep" == true ]]; then
    echo "[SITL] 降落完成，保持场景。按 Ctrl+C 结束。"
    wait "$launch"
fi
