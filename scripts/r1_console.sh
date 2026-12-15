#!/usr/bin/env bash
# Launch only for an authorized R1 slot. This starts no physical robot drivers.
set -euo pipefail
cd "$(dirname "$0")/.."
host=${R1_HOST:-ypfree@130.237.11.123}
workspace=zyq_console_1214
sock_dir=$(mktemp -d)
sock="$sock_dir/ssh"
viewer=
fleet_helper=
cleanup() {
    if [[ -n "$fleet_helper" ]]; then kill "$fleet_helper" 2>/dev/null || true; fi
    if [[ -n "$viewer" ]]; then kill "$viewer" 2>/dev/null || true; fi
    ssh -S "$sock" -O exit "$host" 2>/dev/null || true
    rmdir "$sock_dir" 2>/dev/null || true
}
trap cleanup EXIT
auth=()
key="$HOME/.ssh/kth_rescue_console"
if [[ "$host" == ypfree@130.237.11.123 && $# == 0 && -f "$key" && ${R1_LLM:-1} == 1 ]]; then
    auth=(-i "$key" -o IdentitiesOnly=yes -o BatchMode=yes)
elif [[ "$host" == ypfree@130.237.11.123 && ${1:-} == --deploy ]]; then
    # Avoid presenting the forced-command desktop key from ssh-agent during --deploy.
    auth=(-o IdentitiesOnly=yes)
fi
ssh "${auth[@]}" -M -S "$sock" -fNT -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
    -L 127.0.0.1:19096:127.0.0.1:19096 "$host"
remote=(ssh -S "$sock" "$host")
if [[ ${1:-} == --deploy ]]; then
    shift
    "${remote[@]}" "umask 077; mkdir -p $workspace && cd $workspace && flock -n console.lock true"
    rsync -a -e "ssh -S $sock" --exclude __pycache__ src scripts pixi.lock pixi.toml "$host:$workspace/"
    if ! "${remote[@]}" "test -x $workspace/pixi"; then
        rsync -aL -e "ssh -S $sock" "$(command -v pixi)" "$host:$workspace/pixi"
    fi
    "${remote[@]}" "cd $workspace && ./pixi install --locked && ./pixi run --locked colcon build --symlink-install"
fi
if [[ $# != 0 ]]; then echo "Usage: $0 [--deploy]" >&2; exit 2; fi
# The laptop owns robot SSH connections; the R1 browser only sends requests.
python3 scripts/fleet_local.py &
fleet_helper=$!
# Do not open a stale page on a failed SSH forward.
(
    for attempt in {1..150}; do
        if python3 -c 'import urllib.request; urllib.request.urlopen("http://127.0.0.1:19096/api/view",timeout=1)' 2>/dev/null; then
            if [[ "${OPEN_BROWSER:-1}" == 1 ]]; then
                xdg-open http://127.0.0.1:19096/ >/dev/null 2>&1 || true
            fi
            if [[ "${RVIZ:-0}" == 1 ]]; then exec scripts/console_view.sh; fi
            exit 0
        fi
        sleep 1
    done
) &
viewer=$!
echo "http://127.0.0.1:19096/  ·  Press Ctrl+C after stopping the stage and saving results."
ssh -S "$sock" -tt "$host" "cd $workspace && R1_LLM=$([[ ${R1_LLM:-1} == 0 ]] && echo 0 || echo 1) bash scripts/console_server.sh"
