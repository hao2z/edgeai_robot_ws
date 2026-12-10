#!/usr/bin/env bash
set -euo pipefail
[[ $(id -u) == 0 ]] || { echo "Run inside the dedicated benchmark container as root." >&2; exit 1; }
apt-get update -qq
apt-get install -y --no-install-recommends ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-cv-bridge python3-opencv python3-pil libtbb-dev libboost-serialization-dev libboost-thread-dev nlohmann-json3-dev libceres-dev libxtensor-dev libxsimd-dev xtl-dev
rm -rf /var/lib/apt/lists/*
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root"
export EDGEAI_BUILD_ROOT=/opt/edgeai/benchmark-build EDGEAI_NATIVE_CACHE=/opt/edgeai/benchmark-cache
export CMAKE_BUILD_PARALLEL_LEVEL=4
# Generated upstream build input may have been copied from another host UID.
if [[ -d $EDGEAI_NATIVE_CACHE/frontier-upstream ]]; then
    chown -R "$(id -u):$(id -g)" "$EDGEAI_NATIVE_CACHE/frontier-upstream"
fi
bash scripts/setup/build-frontier-runtime.sh
bash scripts/setup/build-workspace.sh --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
