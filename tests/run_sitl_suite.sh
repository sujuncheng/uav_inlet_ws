#!/usr/bin/env bash
# Each run is isolated. A fault test passes only if its explicit postconditions hold.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || { echo "请在编译结束后再启动回归" >&2; exit 1; }
suite="$(mktemp -d "$PWD/logs/suite_XXXXXX")"
run_case() {
    local name="$1" vehicle="$2" visible="$3" fault="$4" rc=0 run
    echo "[suite] $name"
    INLET_SIM_MODEL="$vehicle" INLET_SIM_FAULT="$fault" bash start_sim.sh --visible "$visible" \
        >"$suite/$name.log" 2>&1 || rc=$?
    run="$(sed -n '1s/^\[SITL\] //p' "$suite/$name.log")"
    if [[ "$name" == "two" || "$name" == "three" || "$fault" == "no_ack" ]]; then
        if [[ "$rc" != 1 ]] || ! python3 tests/check_rejection.py "$run" "$name"; then
            tail -30 "$suite/$name.log"; exit 1;
        fi
    else
        [[ "$rc" == 0 ]] || { tail -35 "$suite/$name.log"; exit 1; }
        grep -E 'error_xy_m|ground_delay_s|\[SITL\] PASS' "$suite/$name.log"
    fi
}
run_case four   iris_vision UDLR none
run_case offboard iris_vision UDLR offboard
run_case edge   iris_vision UDLR edge
run_case blink  iris_vision UDLR blink
run_case three  iris_vision ULR  none
run_case two    iris_vision UD   none
run_case lost   iris_vision UDLR lost
if grep -q 'release_enabled=false' "$suite/four.log"; then
    echo "[suite] 已验证禁用投放，本轮不注入舵机回执故障"
else
    run_case no_ack iris_vision UDLR no_ack
fi
# Run the GPS comparison last so a noisy position estimate cannot prevent
# the default vision-odometry regression and fault checks from running.
run_case gps    iris        UDLR none
echo "[suite] PASS  $suite"
