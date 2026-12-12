#!/usr/bin/env bash
# Release 2026-12-11. Recreate the verified environment; never overwrite a workspace.
set -Eeuo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/student_v2_common.sh"
print_robot_config
[[ ! -e "$STUDENT_WS" && ! -L "$STUDENT_WS" ]] || fail "Student workspace already exists; inspect/reuse it, or use guarded cleanup first"
RELEASE_ENV="$SCRIPT_DIR/../locks/$ROBOT_ID"
[[ -f "$RELEASE_ENV/pixi.toml" && -f "$RELEASE_ENV/pixi.lock" ]] || fail "No verified release environment for $ROBOT_ID; Dopey remains pending"
PIXI="$HOME/.pixi/bin/pixi"
[[ -x "$PIXI" ]] || fail "Pixi executable not found: $PIXI"
# Do not inherit Happy's public hardware wrapper/CUDA override into student setup.
[[ -z "${CONDA_OVERRIDE_CUDA:-}" ]] || fail "Use a fresh shell without CONDA_OVERRIDE_CUDA for student setup"
mkdir -- "$STUDENT_WS"
cp -- "$RELEASE_ENV/pixi.toml" "$RELEASE_ENV/pixi.lock" "$STUDENT_WS/"
cd "$STUDENT_WS"
"$PIXI" install --locked
"$PIXI" run --frozen python -c 'import rclpy, nav_msgs, nav2_msgs, geometry_msgs, sensor_msgs, networkx; print("PASS: imports")'
ACTUAL_DOMAIN="$("$PIXI" run --frozen printenv ROS_DOMAIN_ID)"
[[ "$ACTUAL_DOMAIN" == "$ROS_DOMAIN_ID" ]] || fail "ROS Domain mismatch"
for package in slam_toolbox nav2_bringup nav2_controller nav2_planner ros2node ros2launch ros2param ros2service ros2lifecycle ros2action; do
  "$PIXI" run --frozen ros2 pkg prefix "$package"
done
printf 'PASS: Student Pixi environment initialized from release lock\n'
