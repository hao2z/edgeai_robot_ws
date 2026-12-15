#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/display/configure-desktop.sh"
# Shared monitor uses the original TF stream without a second dynamic cache.
exec bash "$root/scripts/ros/with-ros-env.sh" bash -c '
  source "$EDGEAI_BUILD_ROOT/install/local_setup.bash"
  exec rviz2 -d "$1" --ros-args -p use_sim_time:="$2"
' monitor "$1" "${2:-true}"
