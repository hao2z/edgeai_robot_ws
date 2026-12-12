#!/usr/bin/env bash
# Common configuration for the four KTH EdgeAI robots.
set -Eeuo pipefail
fail() { echo "ERROR: $*" >&2; exit 1; }
USER_NAME="$(id -un)"
HOST_NAME="$(hostname -s | tr '[:upper:]' '[:lower:]')"
case "$USER_NAME" in
  grumpy)       ROBOT_ID=grumpy; ROS_DOMAIN_ID=5; EDGE_CONTROL_PORT=8767 ;;
  bashful)      ROBOT_ID=bashful; ROS_DOMAIN_ID=0; EDGE_CONTROL_PORT=8777 ;;
  dopey)        ROBOT_ID=dopey; ROS_DOMAIN_ID=3; EDGE_CONTROL_PORT=8787 ;;
  happy-wheels) ROBOT_ID=happy-wheels; ROS_DOMAIN_ID=2; EDGE_CONTROL_PORT=8797 ;;
  *) fail "Unknown robot account: $USER_NAME" ;;
esac
case "$HOST_NAME" in
  "$ROBOT_ID"|"$ROBOT_ID"-*) ;;
  *) fail "Robot account and hostname do not match: $USER_NAME / $HOST_NAME" ;;
esac
BASE_WS="$HOME/dd2419_ws"
STUDENT_WS="$HOME/student_ws"
STUDENT_ENV="$STUDENT_WS/.pixi/envs/default"
[[ "$HOME" == /home/* ]] || fail "Unexpected HOME directory"
[[ -d "$BASE_WS" && ! -L "$BASE_WS" ]] || fail "Organizer workspace missing or symlinked"
[[ ! -L "$STUDENT_WS" ]] || fail "Student workspace must not be a symlink"
print_robot_config() {
  printf 'Robot: %s\nROS_DOMAIN_ID: %s\nEdge control port: %s\n' "$ROBOT_ID" "$ROS_DOMAIN_ID" "$EDGE_CONTROL_PORT"
}
