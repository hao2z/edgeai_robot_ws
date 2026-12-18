#!/usr/bin/env bash
# Linux live-event window: follow events.log until the monitor's lifetime file is removed.
# Usage: follow_events.sh EVENTS_LOG [LIFETIME_FILE]
set -uo pipefail
events=$1
lifetime=${2:-}
printf '\033]0;EdgeAI ROS Live Monitor\007'
echo "Live key events: $events"
echo 'Raw simulator/planner/navigation logs are saved in the same session directory.'
# Highlight errors and warnings; every other line passes through unchanged.
tail -n 60 -F "$events" 2>/dev/null |
    GREP_COLORS='mt=01;31' grep --line-buffered --color=always -E '\[ERROR\]|\[WARN\]|$' &
follower=$!
trap 'kill "$follower" 2>/dev/null' EXIT INT TERM
if [[ -n $lifetime ]]; then
    while [[ -e $lifetime ]]; do sleep 0.5; done
else
    wait "$follower"
fi
