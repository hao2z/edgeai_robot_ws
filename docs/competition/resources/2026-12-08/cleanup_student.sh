#!/usr/bin/env bash
set -Eeuo pipefail

# Refuses cleanup if student executables are still running.
# Never terminates processes or touches shared robot components.
WS="$HOME/student_ws"
BASE="$HOME/dd2419_ws"
PIXI="$BASE/.pixi/envs/default"

fail() { echo "ERROR: $*" >&2; exit 1; }
[[ $# -eq 0 ]] || fail "Usage: $0"
[[ "$WS" == "$HOME/student_ws" && "$WS" != /student_ws ]] || fail "Unsafe workspace path"
[[ ! -L "$WS" ]] || fail "Refusing to delete symlinked workspace"
if [[ ! -e "$WS" ]]; then
  echo "No student workspace to clean."
  exit 0
fi
[[ -d "$WS" ]] || fail "Workspace path is not a directory"

# Match student script paths in running process commands; refuse rather than kill.
# Check from outside the target directory to avoid matching this script's shell.
if pgrep -af -- "${WS}/(install|src)/"; then
  fail "Student processes may still be running. Stop them normally before cleanup."
fi

# Do not follow symlinks and do not touch any public directory.
rm -rf -- "$WS"
echo "Removed $WS; shared dd2419_ws, robot_startup and robot_bridge_ws were not changed."

# A successful /odom sample is stronger evidence than a process-only check.
if [[ -x "$PIXI/bin/ros2" && -f "$BASE/pixi.toml" ]]; then
  DOMAIN="$($PIXI/bin/python - "$BASE/pixi.toml" <<'PY'
import sys, tomllib
with open(sys.argv[1], 'rb') as f: data=tomllib.load(f)
print(data.get('activation', {}).get('env', {}).get('ROS_DOMAIN_ID', ''))
PY
)"
  echo "Checking shared /odom (up to 8 seconds; hardware must already be running)..."
  if [[ -n "$DOMAIN" ]]; then
    if timeout 8s env ROS_DOMAIN_ID="$DOMAIN" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "$PIXI/bin/ros2" topic echo --once /odom >/dev/null 2>&1; then
      echo "PASS: Public /odom still publishes."
    else
      echo "WARNING: No /odom sample received. Verify organizer services are running."
    fi
  else
    echo "WARNING: ROS_DOMAIN_ID not configured in pixi.toml; verify /odom manually."
  fi
fi
