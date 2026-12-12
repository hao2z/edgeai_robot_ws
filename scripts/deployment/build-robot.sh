#!/usr/bin/env bash
# Student-owned Pixi overlay and build; no sudo, hardware changes, or motion.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
deployment_root="$(dirname "$PROJECT_ROOT")"
environment="$deployment_root/environment"
pixi="$HOME/.pixi/bin/pixi"
mkdir -p "$environment"
export PATH="$HOME/.pixi/bin:$PATH"
unset CONDA_OVERRIDE_CUDA
export ROS_DISTRO=jazzy EDGEAI_ROS_BACKEND=pixi
export EDGEAI_ENV_MANIFEST="$environment/pixi.toml"
export EDGEAI_BUILD_ROOT="$deployment_root/build"
export EDGEAI_NAV_CACHE="$deployment_root/cache"
export CMAKE_BUILD_PARALLEL_LEVEL=2
export EDGEAI_BUILD_TESTING=OFF
retry_network() {
    local attempt
    for attempt in 1 2 3; do
        if "$@"; then return 0; fi
        echo "Dependency operation failed (attempt $attempt/3)." >&2
        [[ $attempt -eq 3 ]] && return 1
        sleep 2
    done
}
if [[ ! -f "$environment/pixi.toml" ]]; then
    template="$HOME/student_ws"
    if [[ ! -f "$template/pixi.toml" || ! -f "$template/pixi.lock" ]]; then
        template="$PROJECT_ROOT/docs/competition/Robot testing materias updated/locks/$(id -un)"
    fi
    if [[ ! -f "$template/pixi.toml" || ! -f "$template/pixi.lock" ]]; then
        echo "No student environment or verified per-robot release lock available for $(id -un)." >&2
        exit 1
    fi
    cp "$template/pixi.toml" "$template/pixi.lock" "$environment/"
fi
network_helper="$PROJECT_ROOT/scripts/deployment/dependency_network.py"
retry_network python3 "$network_helper" "$pixi" install --manifest-path "$EDGEAI_ENV_MANIFEST" --locked
if [[ ! -f "$environment/.edgeai-build-dependencies-v1" ]]; then
    retry_network python3 "$network_helper" "$pixi" add --manifest-path "$EDGEAI_ENV_MANIFEST" \
        'cxx-compiler' 'cmake>=3.20,<4' make pkg-config colcon-common-extensions \
        nlohmann_json libboost-devel tbb-devel scipy pillow pyyaml \
        ros-jazzy-topic-tools ros-jazzy-robot-state-publisher ros-jazzy-xacro
    touch "$environment/.edgeai-build-dependencies-v1"
fi
# Do not inherit a public hardware domain or an active simulation clock.
application_domain=$("$pixi" run --manifest-path "$EDGEAI_ENV_MANIFEST" --frozen \
    python3 "$PROJECT_ROOT/scripts/deployment/prepare_robot_environment.py")
export ROS_DOMAIN_ID="$application_domain"
cat > "$deployment_root/env.sh" <<EOF
export EDGEAI_ROS_BACKEND=pixi
export EDGEAI_ENV_MANIFEST="$EDGEAI_ENV_MANIFEST"
export EDGEAI_BUILD_ROOT="$EDGEAI_BUILD_ROOT"
export EDGEAI_NAV_CACHE="$EDGEAI_NAV_CACHE"
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=$application_domain
EOF
cd "$PROJECT_ROOT"
frontier_inputs=$( { find src/edgeai_exploration/tools -type f ! -name '*.pyc' -print0 | sort -z | xargs -0 sha256sum; \
    sha256sum scripts/setup/build-frontier-runtime.sh "$environment/pixi.lock"; } | sha256sum | cut -d' ' -f1)
frontier_stamp="$EDGEAI_NAV_CACHE/frontier-build-inputs.sha256"
if [[ -f "$EDGEAI_NAV_CACHE/frontier-install/setup.bash" && -f "$frontier_stamp" && $(cat "$frontier_stamp") == "$frontier_inputs" ]]; then
    echo 'Reusing the unchanged frontier runtime.'
else
    bash scripts/setup/build-frontier-runtime.sh
    printf '%s\n' "$frontier_inputs" > "$frontier_stamp"
fi
bash scripts/setup/build-workspace.sh \
    --packages-ignore edgeai_simulation edgeai_navigation_rviz \
    --executor sequential \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
bash scripts/ros/ros-command.sh python3 scripts/deployment/verify_robot.py
