#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Validation and help need only the Python dependencies, even before a Catkin build.
for option in "$@"; do
    case "$option" in
        --check|--help|-h) exec python3 "$root/tools/launch_sensors.py" "$@" ;;
    esac
done
# Keep relative command-line paths relative to the caller.
[[ -r "$root/devel/setup.bash" ]] || { echo "请先运行 bash build.sh" >&2; exit 1; }
# shellcheck disable=SC1090
source "$root/devel/setup.bash"
exec python3 "$root/tools/launch_sensors.py" "$@"
