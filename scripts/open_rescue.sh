#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"
if python3 -c 'import urllib.request; urllib.request.urlopen("http://127.0.0.1:19096/api/view", timeout=2)' >/dev/null 2>&1; then
    if ! python3 -c 'import urllib.request; r=urllib.request.Request("http://127.0.0.1:19097/status",headers={"Origin":"http://127.0.0.1:19096"}); urllib.request.urlopen(r,timeout=1)' >/dev/null 2>&1; then
        nohup python3 scripts/fleet_local.py </dev/null >/tmp/kth-fleet-local.log 2>&1 &
    fi
    exec xdg-open http://127.0.0.1:19096/
fi
if ! ./scripts/r1_console.sh; then
    read -rp "Could not open R1. Press Enter to close."
    exit 1
fi
