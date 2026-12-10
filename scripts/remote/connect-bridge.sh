#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
domain=${1:-198}
endpoint=${2:?usage: connect-bridge.sh domain tcp/host:port}
cache="${EDGEAI_BRIDGE_CACHE:-$HOME/.cache/edgeai-bridge/1.10.2}"
if [[ ! -x "$cache/zenoh-bridge-ros2dds" ]]; then
    bash "$root/scripts/remote/install-bridge.sh" "$cache"
fi
mkdir -p "$root/runtime"
exec 9>"$root/runtime/bridge-$domain.lock"
flock -n 9 || { echo "Bridge for DDS domain $domain already running" >&2; exit 1; }
config="$root/runtime/bridge-$domain.json"
python3 "$root/scripts/remote/bridge_config.py" --role local --domain "$domain" \
    --endpoint "$endpoint" --token-file "$root/runtime/r1-bridge.key" \
    --routes "${EDGEAI_BRIDGE_ROUTES:-$root/scripts/remote/probe-routes.json}" --output "$config"
export ROS_DISTRO=jazzy
export RUST_LOG=${RUST_LOG:-warn}
exec "$cache/zenoh-bridge-ros2dds" -c "$config"
