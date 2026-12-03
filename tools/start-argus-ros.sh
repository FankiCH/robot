#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
scene=${1:-patrol}
if (($#)); then shift; fi
case "$scene" in
    patrol|lidar|depth) ;;
    *) printf 'Choose patrol, lidar or depth.\n' >&2; exit 2 ;;
esac
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    printf 'Install ROS 2 Jazzy and the dependencies in ROS.md.\n' >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
if ! command -v colcon >/dev/null; then
    printf 'Install python3-colcon-common-extensions.\n' >&2
    exit 1
fi
for package in webots_ros2_driver nav2_bringup dwb_core vision_msgs; do
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
        printf 'Missing ROS package: %s. See ROS.md.\n' "$package" >&2
        exit 1
    fi
done
if [[ -d "/mnt/c/Program Files/Webots" && "${WEBOTS_HOME:-}" != /* ]]; then
    export WEBOTS_HOME="/mnt/c/Program Files/Webots"
fi
fingerprint=$(printf '%s' "$root" | cksum | cut -d ' ' -f 1)
cache="${XDG_CACHE_HOME:-$HOME/.cache}/argus_ros/$fingerprint"
mkdir -p -- "$cache"
cd -- "$cache"
colcon --log-base "$cache/log" build --base-paths "$root/ros2_ws/src" --packages-select argus \
    --build-base "$cache/build" --install-base "$cache/install"
source "$cache/install/setup.bash"
diagnostics_root="$root/recordings/ros/diagnostics"
mkdir -p -- "$diagnostics_root"
diagnostics=$(mktemp -d "$diagnostics_root/$(date +%Y%m%d_%H%M%S)_XXXXXX")
export ROS_LOG_DIR="$diagnostics"
printf 'Argus diagnostics: %s\n' "$diagnostics"
exec ros2 launch argus simulation.launch.py "scene:=$scene" "output:=$root/recordings/ros" \
    "diagnostics:=$diagnostics" "$@"
