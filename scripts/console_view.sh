#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
eval "$(pixi shell-hook --locked)"
source install/setup.bash
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CYCLONEDDS_URI="file://$PWD/scripts/task1_cyclonedds.xml"
python -m edgeai_autonomy.console_view &
bridge=$!
rviz2 -d scripts/console.rviz &
rviz=$!
trap 'kill "$bridge" "$rviz" 2>/dev/null || true' EXIT
trap 'exit 0' INT TERM HUP
wait "$rviz"
