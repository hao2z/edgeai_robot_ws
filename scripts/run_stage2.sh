#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/edgeai_autonomy_${UID}.lock"
flock -n 9 || { echo 'Another autonomy demo is already running.' >&2; exit 1; }
if ! command -v pixi >/dev/null 2>&1; then export PATH="$ROOT/../tools/bin:$PATH"; fi
command -v pixi >/dev/null 2>&1 || { echo 'Install Pixi and add it to PATH.' >&2; exit 1; }
eval "$(pixi shell-hook)"
[[ -f install/setup.bash ]] || { echo 'Build the workspace first.' >&2; exit 1; }
source install/setup.bash
# Use the discrete GPU for Gazebo sensors, Gazebo GUI and RViz on hybrid laptops.
# EDGEAI_GPU=off preserves the system renderer for machines without NVIDIA.
if [[ "${EDGEAI_GPU:-auto}" != off ]] && nvidia-smi -L >/dev/null 2>&1; then
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __VK_LAYER_NV_optimus=NVIDIA_only
    echo 'Rendering: NVIDIA PRIME offload enabled'
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# Discovery scope alone does not bind Cyclone DDS data sockets to loopback.
# This entry point is a local simulator; keep it independent of Wi-Fi changes.
export CYCLONEDDS_URI="file://$ROOT/scripts/task1_cyclonedds.xml"
export GZ_IP=127.0.0.1
export GZ_PARTITION="edgeai_autonomy_${USER}_$$"
exec python -m edgeai_autonomy.stage2 --config "$ROOT/src/edgeai_autonomy/config/stage2.yaml" "$@"
