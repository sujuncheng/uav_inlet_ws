#!/usr/bin/env bash
# ROS only on loopback. Replace the camera capture boundary inside a private mount namespace.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
[[ $# == 0 || ( $# == 1 && ( "$1" == --serial || "$1" == --offboard ) ) ]] || exit 2
export INLET_LAUNCH_TEST="${1:-preview}"
mkdir -p logs
exec 8>logs/build.lock
flock -sn 8 || exit 1
# shellcheck disable=SC1091
source devel/setup.bash
export ROS_HOME
ROS_HOME="$(mktemp -d "$PWD/logs/entries_XXXXXX")"
echo "[launchers] $ROS_HOME"
exec unshare --user --map-root-user --mount --net --pid --fork --mount-proc --kill-child bash -e <<'SH'
ip link set lo up
unset ROS_HOSTNAME ROS_NAMESPACE ROS_LOG_DIR
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
base="${UAV_BASE_WS:-$HOME/uav_base_ws}"
mkdir "$ROS_HOME/base"
ln -s "$base/scripts" "$base/src" "$ROS_HOME/base/"
# Do not allow any path from this test to the real platform launcher.
export UAV_BASE_WS="$ROS_HOME/base"
echo 'exec python3 "$PWD/tests/launcher_fixture.py" controller' > "$UAV_BASE_WS/start_physical.sh"
cat > "$ROS_HOME/capture.py" <<'PY'
from contextlib import contextmanager
import os
import cv2
from .configuration import capture_options

@contextmanager
def open_camera(**options):
    assert options["device"] == 4095
    img = cv2.imread(os.path.join(os.environ["ROS_HOME"], "test.png"))
    class Frames:
        def isOpened(self):
            return True
        def read(self):
            return True, img
    yield Frames()
PY
mount --bind "$ROS_HOME/capture.py" "$base/src/uav_cam/src/uav_cam/capture.py"
python3 -c 'import os, uav_cam.capture as c; assert os.path.samefile(c.__file__, os.environ["ROS_HOME"]+"/capture.py")'
if [[ "$INLET_LAUNCH_TEST" == --serial ]] && ! rospack find rosserial_python >/dev/null 2>&1; then
    # A local test dependency mirrors run_serial.sh. Modify the environment
    # only inside this mount namespace, including when the entry reloads Catkin.
    export ROSSERIAL_PREFIX="${ROSSERIAL_PREFIX:-$HOME/.cache/uav_inlet_ws/test-deps/opt/ros/noetic}"
    test -f "$ROSSERIAL_PREFIX/.catkin" || { echo "缺少 rosserial_python"; exit 1; }
    cat devel/setup.bash > "$ROS_HOME/test_setup.bash"
    cat >>"$ROS_HOME/test_setup.bash" <<'ENV'
export CMAKE_PREFIX_PATH="$ROSSERIAL_PREFIX:$CMAKE_PREFIX_PATH"
export ROS_PACKAGE_PATH="$ROSSERIAL_PREFIX/share:$ROS_PACKAGE_PATH"
export PYTHONPATH="$ROSSERIAL_PREFIX/lib/python3/dist-packages:$PYTHONPATH"
ENV
    mount --bind "$ROS_HOME/test_setup.bash" devel/setup.bash
    source devel/setup.bash
fi
timeout -k 3 75 python3 tests/launcher_fixture.py
SH
