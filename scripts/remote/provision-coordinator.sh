#!/usr/bin/env bash
# Invoke with sudo. All paths and the Docker target are fixed deployment artifacts.
set -euo pipefail
[[ $EUID == 0 ]] || { echo 'Provision/Deploy requires sudo.' >&2; exit 1; }
mode=${1:-provision}
[[ $mode == provision || $mode == deploy ]] || exit 2
# Uploaded to <ssh-user-home>/edgeai-coordinator/scripts/ by R1-Coordinator.ps1.
home=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
user_home=$(dirname "$home")
container=edgeai-coordinator-dev
docker inspect "$container" >/dev/null
docker start "$container" >/dev/null
if [[ $mode == provision ]] || ! docker exec "$container" dpkg -s ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager ros-jazzy-slam-toolbox python3-opencv ros-jazzy-cv-bridge >/dev/null 2>&1; then
    docker exec "$container" bash -c 'apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends python3-opencv ros-jazzy-cv-bridge python3-yaml python3-numpy python3-pil python3-colcon-common-extensions ros-jazzy-behaviortree-cpp nlohmann-json3-dev ros-jazzy-nav2-msgs ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager ros-jazzy-slam-toolbox ros-jazzy-sensor-msgs ros-jazzy-lifecycle-msgs ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-rmw-cyclonedds-cpp'
fi
# Never deploy over a live build/session, or replace its supervisor.
if [[ -f $home/run/coordinator.key ]]; then
    if python3 -c 'import socket; socket.create_connection(("127.0.0.1",18990), 2).close()' 2>/dev/null; then
        python3 "$home/scripts/coordinator_ctl.py" status > "$home/run/coordinator-status.json" || exit 1
    python3 - "$home/run/coordinator-status.json" <<'PY'
import json, sys
if json.load(open(sys.argv[1]))['running']:
    raise SystemExit('Stop active coordinator/build before Deploy')
PY
    elif [[ $mode != provision ]]; then
        echo 'Supervisor unavailable; run Provision to recover it.' >&2
        exit 1
    fi
fi
mkdir -p "$home/run"
if [[ ! -f $home/run/coordinator.key ]]; then
    umask 077
    python3 -c 'import secrets; print(secrets.token_hex(32))' > "$home/run/coordinator.key"
fi
chown 1001:1001 "$home/run/coordinator.key"
chmod 600 "$home/run/coordinator.key"
docker exec "$container" bash -c 'mkdir -p /opt/edgeai/project /opt/edgeai/build "$1/edgeai-coordinator/run/logs" /opt/edgeai/control; chown -R 1001:1001 /opt/edgeai "$1"' _ "$user_home"
if [[ -f $home/project.tar.gz ]]; then
    # Archive is generated from canonical local files; exclude runtime and build artifacts.
    docker cp "$home/project.tar.gz" "$container:/opt/edgeai/project.tar.gz"
    docker exec "$container" bash -c 'mkdir -p /opt/edgeai/incoming; tar -xzf /opt/edgeai/project.tar.gz -C /opt/edgeai/incoming; mv /opt/edgeai/project /opt/edgeai/previous-$(date +%s); mv /opt/edgeai/incoming /opt/edgeai/project; chown -R 1001:1001 /opt/edgeai/project; rm -f /opt/edgeai/build/coordinator-build.ok'
fi
docker cp "$home/scripts/coordinator_service.py" "$container:/opt/edgeai/control/coordinator_service.py"
docker cp "$home/scripts/bridge_config.py" "$container:/opt/edgeai/control/bridge_config.py"
docker cp "$home/run/coordinator.key" "$container:/opt/edgeai/control/coordinator.key"
if [[ -f $home/run/bridge.key ]]; then
    docker cp "$home/run/bridge.key" "$container:/opt/edgeai/control/bridge.key"
else
    echo 'Missing bridge.key; deploy the bridge credential before enabling HTTP Task2B.' >&2
fi
if [[ -f $user_home/edgeai-inference/api.key ]]; then
    docker exec "$container" mkdir -p "$user_home/edgeai-inference"
    docker cp "$user_home/edgeai-inference/api.key" "$container:$user_home/edgeai-inference/api.key"
    docker exec "$container" bash -c 'chown -R 1001:1001 "$1"; chmod 700 "$1"; chmod 600 "$1/api.key"' _ "$user_home/edgeai-inference"
fi
docker exec "$container" bash -c 'chown 1001:1001 /opt/edgeai/control/*; chmod 600 /opt/edgeai/control/*.key; if test -f /opt/edgeai/control/supervisor.pid; then pid=$(cat /opt/edgeai/control/supervisor.pid); if test -r /proc/$pid/cmdline && grep -q coordinator_service.py /proc/$pid/cmdline; then kill -TERM "$pid"; for _ in {1..30}; do test -e /proc/$pid || break; sleep 1; done; test ! -e /proc/$pid; fi; fi'
docker exec -d --user 1001:1001 -e HOME="$user_home" "$container" bash -c 'echo $$ > /opt/edgeai/control/supervisor.pid; exec python3 /opt/edgeai/control/coordinator_service.py --token-file /opt/edgeai/control/coordinator.key >> /opt/edgeai/control/supervisor.log 2>&1'
echo 'Coordinator supervisor provisioned on loopback:18990; use ordinary SSH coordinator_ctl.py.'
