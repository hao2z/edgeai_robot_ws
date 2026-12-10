#!/usr/bin/env bash
# Run over SSH as root. Only named benchmark resources are managed here.
set -euo pipefail
base=/home/ypfree/edgeai-simulation-benchmark
container=edgeai-simulation-benchmark
image=edgeai-simulation-benchmark:jazzy
case ${1:-status} in
  prepare)
    mkdir -p "$base/context" "$base/results"
    [[ -f $base/project.tar.gz && -f $base/context/Dockerfile ]]
    docker image inspect "$image" >/dev/null 2>&1 || docker build -t "$image" "$base/context"
    if ! docker container inspect "$container" >/dev/null 2>&1; then
      gpu=()
      # Read-only host driver mounts; no driver install, runtime reconfiguration,
      # host networking, privileged container or changes to other GPU users.
      for device in /dev/nvidia0 /dev/nvidiactl /dev/nvidia-uvm /dev/dri/renderD128; do
        [[ ! -e $device ]] || gpu+=(--device "$device")
      done
      while read -r soname _ _ path; do
        [[ -f $path ]] || continue
        gpu+=(--mount "type=bind,source=$(readlink -f "$path"),target=/usr/lib/x86_64-linux-gnu/$soname,readonly")
      done < <(ldconfig -p | awk '/lib(EGL_nvidia|GLX_nvidia|nvidia-|cuda\.so)/ {print}')
      [[ ! -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]] || gpu+=(--mount 'type=bind,source=/usr/share/glvnd/egl_vendor.d/10_nvidia.json,target=/usr/share/glvnd/egl_vendor.d/10_nvidia.json,readonly')
      docker run -d --name "$container" --label edgeai.purpose=simulation-benchmark \
        --shm-size 512m --network none \
        --mount "type=bind,source=$base/results,target=/opt/edgeai/results" \
        "${gpu[@]}" "$image" >/dev/null
    fi
    docker start "$container" >/dev/null
    docker cp "$base/project.tar.gz" "$container:/tmp/project.tar.gz"
    docker exec "$container" bash -c 'set -e; mkdir -p /opt/edgeai/project; tar -xzf /tmp/project.tar.gz -C /opt/edgeai/project; rm /tmp/project.tar.gz; cd /opt/edgeai/project; bash scripts/setup/build-workspace.sh --packages-select edgeai_robot_description edgeai_simulation --executor sequential --cmake-args -DBUILD_TESTING=OFF'
    ;;
  run)
    case_name=${2:-all}
    [[ $case_name == physics || $case_name == lidar || $case_name == rgbd || $case_name == all ]]
    label=${3:-$case_name}
    [[ $label =~ ^[a-zA-Z0-9_-]+$ ]]
    docker start "$container" >/dev/null
    docker exec "$container" bash -c 'set -e; cd /opt/edgeai/project; source /opt/ros/jazzy/setup.bash; source /opt/edgeai/benchmark-build/install/local_setup.bash; exec python3 scripts/simulation/benchmark_four_robots.py --headless-rendering --case "$1" --output "/opt/edgeai/results/$2.json"' benchmark "$case_name" "$label"
    ;;
  full)
    label=${2:-full-mission}
    [[ $label =~ ^[a-zA-Z0-9_-]+$ ]]
    docker start "$container" >/dev/null
    [[ -f $base/results/robots-four-active.yaml ]] || { echo "Create the benchmark fleet manifest in results/robots-four-active.yaml first." >&2; exit 1; }
    docker exec "$container" bash -c 'set -eo pipefail; cd /opt/edgeai/project; export EDGEAI_BUILD_ROOT=/opt/edgeai/benchmark-build EDGEAI_NATIVE_CACHE=/opt/edgeai/benchmark-cache; export EDGEAI_COORDINATOR_HOST=local EDGEAI_HEADLESS_RENDERING=true EDGEAI_GUI=false EDGEAI_RVIZ=false EDGEAI_RUNTIME_PROFILE=performance EDGEAI_ROS_DOMAIN=198 GALLIUM_DRIVER=; export EDGEAI_SESSION_DIR=/opt/edgeai/results/"$1"; export EDGEAI_ROBOTS_FILE=/opt/edgeai/results/robots-four-active.yaml; source /opt/ros/jazzy/setup.bash; source "$EDGEAI_BUILD_ROOT/install/local_setup.bash"; exec bash scripts/ros/with-ros-env.sh bash scripts/simulation/run-autonomous-mission.sh 1200 "$EDGEAI_SESSION_DIR/map" rpp obstacle_rooms rectangle' benchmark "$label"
    ;;
  status)
    docker ps -a --filter "name=^/$container$" --format '{{.Names}} {{.Status}}'
    docker image ls "$image" --format '{{.Repository}}:{{.Tag}} {{.Size}}'
    if docker container inspect "$container" >/dev/null 2>&1; then
      docker inspect --format 'CPU quota={{.HostConfig.NanoCpus}} memory={{.HostConfig.Memory}}' "$container"
    fi
    [[ ! -d $base ]] || du -sh "$base"
    ;;
  stop)
    docker container inspect "$container" >/dev/null 2>&1 && docker stop "$container" >/dev/null
    ;;
  clean)
    # Deliberately no global prune: preserve all other containers/images/caches.
    if docker container inspect "$container" >/dev/null 2>&1; then
      [[ $(docker inspect --format '{{index .Config.Labels "edgeai.purpose"}}' "$container") == simulation-benchmark ]]
      docker rm -f "$container" >/dev/null
    fi
    if docker image inspect "$image" >/dev/null 2>&1; then docker image rm "$image"; fi
    [[ $(realpath -m "$base") == /home/ypfree/edgeai-simulation-benchmark ]]
    rm -rf -- "$base"
    ;;
  *) echo 'Usage: simulation-benchmark.sh prepare|run [physics|lidar|rgbd|all] [label]|full [label]|status|stop|clean' >&2; exit 2 ;;
esac
