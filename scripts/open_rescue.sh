#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"
if python3 -c 'import urllib.request; urllib.request.urlopen("http://127.0.0.1:19096/api/view", timeout=2)' >/dev/null 2>&1; then
    exec xdg-open http://127.0.0.1:19096/
fi
if ! ./scripts/r1_console.sh; then
    read -rp "Could not open R1. Press Enter to close."
    exit 1
fi
