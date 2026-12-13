#!/usr/bin/env bash
# Run in a local terminal with a verified SSH connection to the supervised robot.
set -euo pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
robot_host=${1:-bashful@192.168.137.254}

cd "$repo_dir/src/edgeai_autonomy"
tar -cf - edgeai_autonomy/{bashful_mapping,bashful_velocity_adapter,bashful_velocity_control,guard,motion_safety,mission,stage1,task1_artifacts}.py |
    ssh -o StrictHostKeyChecking=yes -o ConnectTimeout=8 "$robot_host" '
set -eu
project="$HOME/zyq_bashful_mapping"
test -d "$project/feedback_bridge"
tar -xf - -C "$project"
export PATH="$HOME/.pixi/bin:$PATH"
export BRIDGE_WS="$project/feedback_bridge"
export ROBOT_LOG_DIR="$project/panorama_hardware_$(date +%Y%m%d-%H%M%S)"
mkdir "$ROBOT_LOG_DIR"
"$HOME/robot_startup/robot_start.sh" --all >"$ROBOT_LOG_DIR/launcher.log" 2>&1 &
launcher=$!
trap '"'"'kill -TERM "$launcher" 2>/dev/null || true; wait "$launcher" || true'"'"' EXIT
trap '"'"'exit 130'"'"' INT HUP TERM
for i in $(seq 1 90); do
    if ! kill -0 "$launcher" 2>/dev/null; then
        tail -20 "$ROBOT_LOG_DIR/launcher.log"
        exit 1
    fi
    if grep -q "Feedback adapter ready" "$ROBOT_LOG_DIR"/*/velocity_adapter.log 2>/dev/null; then
        break
    fi
    sleep 1
done
grep -q "Feedback adapter ready" "$ROBOT_LOG_DIR"/*/velocity_adapter.log
cd "$HOME/student_ws"
export PYTHONPATH="$project:$project/deps"
output="$project/run-panorama-$(date +%Y%m%d-%H%M%S)"
echo "Results: $output"
timeout -s INT 205 "$HOME/.pixi/bin/pixi" run --frozen python -m edgeai_autonomy.bashful_mapping \
    --config-dir "$project/config" --output "$output" --start-slam --turn-speed .50 \
    --survey-only --rgb-samples 12 --budget 150
'
