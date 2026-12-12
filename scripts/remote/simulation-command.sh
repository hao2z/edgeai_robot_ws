#!/usr/bin/env bash
# Use while R1-Simulation Monitor is connected; addresses the isolated remote sim.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export ROS_DOMAIN_ID=197
export CYCLONEDDS_URI="$(PYTHONPATH="$root/scripts/remote" python3 -c 'from bridge_config import REMOTE_CYCLONEDDS_URI; print(REMOTE_CYCLONEDDS_URI)')"
exec bash "$root/scripts/ros/ros-command.sh" "$@"
