#!/usr/bin/env bash
# Match the normal launcher's ROS/GPU environment, without mission control.
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
source "$root/scripts/display/configure-desktop.sh"
source "$root/scripts/ros/workspace-env.sh"
exec bash "$root/scripts/ros/with-ros-env.sh" bash -c \
    'source "$1/install/local_setup.bash"; exec python3 "$2/scripts/simulation/benchmark_four_robots.py" "${@:3}"' \
    benchmark "$EDGEAI_BUILD_ROOT" "$root" "$@"
