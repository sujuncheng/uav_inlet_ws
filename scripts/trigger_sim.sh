#!/usr/bin/env bash
# Only join the running simulator's private loopback network. Never fall back to a host ROS master.
set -eo pipefail
cd "$(dirname "$0")/.."
lock=logs/sitl.lock
if ! [[ -f "$lock" ]] || flock -n "$lock" true || ! read -r pid <"$lock" ||
   ! [[ "$pid" =~ ^[1-9][0-9]*$ && /proc/$pid/fd/9 -ef "$lock" &&
        -e /proc/$pid/ns/net && ! /proc/$pid/ns/net -ef /proc/self/ns/net ]]; then
    echo "[SITL] 未找到本目录正在运行的隔离仿真。请先启动仿真并等待提示。" >&2
    exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
unset ROS_HOSTNAME http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
echo "[SITL] rosservice call /inlet_sim/start"
if ! reply="$(timeout 10 nsenter --target "$pid" --user --net --preserve-credentials -- \
        rosservice call /inlet_sim/start)"; then
    echo "[SITL] 服务调用失败。仅手动模式的等待期间可启动，请检查仿真终端。" >&2
    exit 1
fi
printf '%s\n' "$reply"
# rosservice exits zero even when TriggerResponse.success is false.
if ! grep -iqx 'success: true' <<<"$reply"; then
    echo "[SITL] 未接受启动信号，请确认仿真在运行、已落地锁桨且未重复触发。" >&2
    exit 1
fi
