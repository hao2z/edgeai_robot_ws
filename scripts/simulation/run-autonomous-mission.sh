#!/usr/bin/env bash
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# Run with the isolated Pixi environment activated; no known arena map is loaded.
set -euo pipefail
ulimit -c 0
export ROS_DISTRO=jazzy
export ROS_DOMAIN_ID=${EDGEAI_ROS_DOMAIN:-87}
exec 9>"$HOME/.cache/edgeai-autonomous-$ROS_DOMAIN_ID.lock"
flock -n 9 || { echo 'An exploration session already uses this ROS domain.' >&2; exit 1; }
export GZ_PARTITION="edgeai_nav2_${ROS_DOMAIN_ID}_$$"
source "$PROJECT_ROOT/scripts/display/configure-desktop.sh"
set +u  # colcon-generated setup scripts expect some variables to be unset.
source "$PROJECT_ROOT/scripts/ros/workspace-env.sh"
source "$EDGEAI_BUILD_ROOT/install/local_setup.bash"
backend=frontier
cache=$EDGEAI_RUNTIME_CACHE
if [[ ${EDGEAI_EXPLORER:-frontier} != frontier ]]; then
    echo 'Only task-managed frontier exploration is supported.' >&2; exit 2
fi
if [[ ! -f "$cache/frontier-install/edgeai-recovery-owner" ]] ||
   ! grep -qx '11864e4ac6789dc81fd71bad51e43339c01deca2 repeat-gain-v4-monitor' "$cache/frontier-install/edgeai-recovery-owner" ||
   ! grep -qx 'frontier-approaches-v1' "$cache/frontier-install/edgeai-recovery-owner"; then
    echo 'Build the coordinated explorer first: bash scripts/setup/build-frontier-runtime.sh' >&2
    exit 1
fi
source "$cache/frontier-install/local_setup.bash"
set -u
duration=${1:-120}
map_basename=${2:-}
controller=${3:-dwb}
export EDGEAI_CONTROLLER=$controller
arena=${4:-obstacle_rooms}
profile=${5:-rectangle}
if [[ $controller == mppi && ( $EDGEAI_ROS_BACKEND == pixi || ${EDGEAI_MPPI_USE_SOURCE:-false} == true ) ]]; then
    if ! grep -qx 'ec1c42d36e85f70574aaa21a9f587585d1de3258' "$cache/mppi-install/edgeai-mppi-backport" 2>/dev/null; then
        echo 'MPPI requires the low-acceleration backport: bash scripts/setup/build-mppi-runtime.sh' >&2
        exit 1
    fi
    if ! grep -qx 'strict-math-v1' "$cache/mppi-install/edgeai-mppi-backport"; then
        echo 'Rebuild MPPI with the numerical math fix: bash scripts/setup/build-mppi-runtime.sh' >&2
        exit 1
    fi
    set +u
    source "$cache/mppi-install/local_setup.bash"
    set -u
fi
gui=${EDGEAI_GUI:-true}
rviz=${EDGEAI_RVIZ:-true}
navigation_test=${EDGEAI_NAVIGATION_TEST:-false}
cooperative_default=false
if [[ ( $arena == midterm || $arena == competition || $arena == rooms || $arena == obstacle_rooms ) && $navigation_test != true && ${EDGEAI_TURN_TEST:-false} != true && ${EDGEAI_SCAN360:-false} != true && ${EDGEAI_RECOVERY_TEST:-false} != true ]]; then
    cooperative_default=true
fi
cooperative=${EDGEAI_COOPERATIVE_RESCUE:-$cooperative_default}
export EDGEAI_COOPERATIVE_RESCUE=$cooperative

if [[ $cooperative == true && ( ( $arena != midterm && $arena != competition && $arena != rooms && $arena != obstacle_rooms ) || $navigation_test == true || ${EDGEAI_TURN_TEST:-false} == true || ${EDGEAI_SCAN360:-false} == true || ${EDGEAI_RECOVERY_TEST:-false} == true ) ]]; then
    echo 'Cooperative rescue requires an integrated rescue arena.' >&2; exit 2
fi
check_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
config_dir="$PROJECT_ROOT/src/edgeai_navigation/config"
mission_config_dir="$PROJECT_ROOT/src/edgeai_mission/config"
sim_dir="$PROJECT_ROOT/src/edgeai_simulation"
exploration_dir="$PROJECT_ROOT/src/edgeai_exploration"
robots_file="$PROJECT_ROOT/config/arenas/robots.yaml"
if [[ $arena == competition || $arena == rooms ]]; then
    robots_file="$PROJECT_ROOT/config/arenas/robots_${arena}.yaml"
fi
targets_config="$PROJECT_ROOT/config/arenas/targets.yaml"
use_robot_pose=false
camera_pose='3.8 -4.35 6 0 0.80 2.288'
if [[ $arena == competition ]]; then
    targets_config="$PROJECT_ROOT/config/arenas/targets_competition.yaml"
elif [[ $arena == rooms ]]; then
    targets_config="$PROJECT_ROOT/config/arenas/targets_rooms.yaml"
elif [[ $arena == obstacle_rooms ]]; then
    robots_file="$PROJECT_ROOT/config/arenas/robots_obstacle_rooms.yaml"
    targets_config="$PROJECT_ROOT/config/arenas/targets_obstacle_rooms.yaml"
    use_robot_pose=true
    camera_pose='0 -4.8 9.5 0 1.10 1.57079632679'
elif [[ $arena == midterm ]]; then
    robots_file="$PROJECT_ROOT/config/arenas/robots_midterm.yaml"
    targets_config="$PROJECT_ROOT/config/arenas/targets_midterm.yaml"
    use_robot_pose=true
    camera_pose='2.5 -3.8 7 0 0.85 1.57079632679'
    export EDGEAI_RESCUE_CONFIG=${EDGEAI_RESCUE_CONFIG:-$mission_config_dir/single_rescue_midterm.yaml}
elif [[ $arena != simple ]]; then
    echo "Unknown arena: $arena" >&2; exit 2
fi
robots_file=${EDGEAI_ROBOTS_FILE:-$robots_file}
if [[ $navigation_test != true && ${EDGEAI_TURN_TEST:-false} != true && ${EDGEAI_RECOVERY_TEST:-false} != true ]]; then
    counts=$(python3 -c 'import sys,yaml; a=yaml.safe_load(open(sys.argv[1])); n=a.get("robot_count","auto"); n=len(a["robots"]) if n=="auto" else n
if type(n) is not int or n not in (1,2,3,4): sys.exit("robot_count must be auto, 1, 2, 3 or 4")
names=[r["name"] for r in a["robots"][:n]]
m=a["mapping_robots"]
for key in ("mapping_robots","search_robots","rescue_robots"):
 group=a[key]
 if not isinstance(group,list) or not group or len(set(group))!=len(group) or not set(group)<=set(names): sys.exit(key+" must explicitly list unique registered names")
print(n,len(m),",".join(m))' "$robots_file")
    read -r robot_count mapping_robot_count mapping_robot_names <<< "$counts"
else
    robot_count=1
    mapping_robot_count=1
    mapping_robot_names=robot1
fi
if [[ $robot_count == 1 ]]; then cooperative=false; fi
joint_mapping=false
if (( mapping_robot_count > 1 )); then joint_mapping=true; fi
export EDGEAI_COOPERATIVE_RESCUE=$cooperative EDGEAI_JOINT_MAPPING=$joint_mapping EDGEAI_MISSION_ROBOT_COUNT=$robot_count
export EDGEAI_MAPPING_ROBOT_COUNT=$mapping_robot_count
EDGEAI_ROBOT_NAMES=$(python3 -c 'import sys,yaml; print(",".join(r["name"] for r in yaml.safe_load(open(sys.argv[1]))["robots"][:int(sys.argv[2])]))' "$robots_file" "$robot_count")
export EDGEAI_ROBOT_NAMES
camera_config=$(python3 -c 'import sys,yaml; a=yaml.safe_load(open(sys.argv[1])); print(a["dictionary"], a["marker_size_m"], a["panel_size_m"])' "$targets_config")
read -r marker_dictionary marker_size suspect_panel_size <<< "$camera_config"
perception_args=(-p "dictionary:=$marker_dictionary" -p "marker_size_m:=$marker_size")
arena_args=("targets_file:=$targets_config" "robots_file:=$robots_file" "use_robot_pose:=$use_robot_pose")
case "$controller" in
    dwb|mppi|rpp) nav_config="$config_dir/nav2_common.yaml" ;;
    *) echo "Unknown controller: $controller" >&2; exit 2 ;;
esac
case "$profile" in
    rectangle) ;;
    *) echo "Unknown profile: $profile" >&2; exit 2 ;;
esac
export EDGEAI_NAV_PROFILE=$profile
temp_dir=${EDGEAI_SESSION_DIR:-$PROJECT_ROOT/tests/results/runs/$(date +%Y%m%d-%H%M%S)-domain$ROS_DOMAIN_ID-$$}
mkdir -p "$temp_dir" "$PROJECT_ROOT/runtime"
if [[ $controller == mppi && ( $EDGEAI_ROS_BACKEND == pixi || ${EDGEAI_MPPI_USE_SOURCE:-false} == true ) ]]; then
    cp "$cache/mppi-install/edgeai-mppi-revision" "$temp_dir/mppi-source-revision.txt"
    cp "$cache/mppi-install/edgeai-mppi-backport" "$temp_dir/mppi-backport-revision.txt"
fi
printf '%s\n' "$EDGEAI_ROS_BACKEND" > "$temp_dir/ros-backend.txt"
printf '%s\n' "$GALLIUM_DRIVER" > "$temp_dir/render-driver.txt"
ros2 pkg prefix nav2_mppi_controller > "$temp_dir/mppi-prefix.txt"
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
export ROS_LOG_DIR="$temp_dir/ros"
python3 "$PROJECT_ROOT/scripts/ros/prepare_navigation_runtime.py" "$nav_config" "$temp_dir/nav2-runtime.yaml"
nav_config="$temp_dir/nav2-runtime.yaml"
depth_obstacles=$(python3 -c 'import sys,yaml; local=yaml.safe_load(open(sys.argv[1]))["local_costmap"]["local_costmap"]["ros__parameters"]; print(str("depth_layer" in local["plugins"] and local["depth_layer"].get("enabled", True)).lower())' "$nav_config")
for name in sim nav explore rviz rosout watch alignment authority perception suspects; do touch "$temp_dir/$name.log"; done
event() {
    local message
    message=$(python3 "$PROJECT_ROOT/scripts/ros/language.py" "$@")
    printf '%s [session] %s\n' "$(date --iso-8601=seconds)" "$message" | tee -a "$temp_dir/events.log"
}
registration="$PROJECT_ROOT/runtime/exploration-$ROS_DOMAIN_ID.json"
python3 - "$registration" "$temp_dir" "$$" "$GZ_PARTITION" "$arena" "$profile" "$duration" <<'PY'
import json, pathlib, sys, os
registration, directory, pid, partition, arena, profile, duration = sys.argv[1:]
record = dict(pid=int(pid), start_ticks=pathlib.Path(f'/proc/{pid}/stat').read_text().split()[21],
              directory=directory, partition=partition, domain=os.environ['ROS_DOMAIN_ID'],
              arena=arena, profile=profile, duration=int(duration))
record['language'] = os.environ.get('EDGEAI_LANGUAGE', 'zh')
record['runtime_profile'] = os.environ.get('EDGEAI_RUNTIME_PROFILE', 'debug')
record['coordinator_host'] = os.environ.get('EDGEAI_COORDINATOR_HOST', 'r1')
record['robot_count'] = int(os.environ['EDGEAI_MISSION_ROBOT_COUNT'])
record['mapping_robot_count'] = int(os.environ['EDGEAI_MAPPING_ROBOT_COUNT'])
record['mode'] = 'isolated_turn_check' if os.environ.get('EDGEAI_TURN_TEST') == 'true' else 'exploration'
if os.environ.get('EDGEAI_RECOVERY_TEST') == 'true':
    record['mode'] = 'native_recovery_check'
if os.environ.get('EDGEAI_NAVIGATION_TEST') == 'true':
    record['mode'] = 'truth_navigation_test'
for path in (pathlib.Path(registration), pathlib.Path(directory)/'session.json'):
    path.write_text(json.dumps(record, indent=2))
PY
printf '%s\n' "$temp_dir" > "$PROJECT_ROOT/runtime/latest-session.txt"
[[ $backend != frontier ]] || touch "$temp_dir/frontier-backend"
python3 -u "$PROJECT_ROOT/scripts/ros/stream_session_logs.py" "$temp_dir" 2>"$temp_dir/stream-errors.log" 9>&- &
tail_pid=$!
sim_pid='' nav_pid='' explore_pid='' rviz_pid='' monitor_pid='' diagnostic_pid='' authority_pid='' command_probe_pid='' perception_pid='' scan_pid='' joint_pid=''
mission_pid=''
monitor_launcher_pid=''
robot_agent_pids=()
cleanup() {
    result=$?
    trap - EXIT INT TERM
    if [[ ! -f "$temp_dir/final-capture" && ${EDGEAI_CAPTURE_ACK:-false} == true ]]; then
        touch "$temp_dir/final-capture"
        for _ in {1..15}; do
            [[ ! -f "$temp_dir/capture-finished" ]] || break
            sleep 1
        done
    fi
    touch "$temp_dir/stopping"
    if [[ -n $joint_pid ]]; then
        local index robot
        for robot in ${mapping_robot_names//,/ }; do
            [[ ! -d "$temp_dir/$robot" ]] || timeout 5s ros2 service call "/$robot/navigation_authority/stop" \
                std_srvs/srv/Trigger '{}' >"$temp_dir/$robot/authority-stop.log" 2>&1 || true
        done
    fi
    event "正在关闭本次测试的仿真、导航与探索进程（退出码 $result），日志保留在 $temp_dir"
    # Let the coordinator cancel active tasks while robot agents still exist;
    # its supervisor keeps the bridges alive during that cancellation.
    [[ -z $mission_pid ]] || kill -TERM "$mission_pid" 2>/dev/null || true
    [[ -z $mission_pid ]] || wait "$mission_pid" 2>/dev/null || true
    for agent in "${robot_agent_pids[@]}"; do kill -TERM "$agent" 2>/dev/null || true; done
    for agent in "${robot_agent_pids[@]}"; do wait "$agent" 2>/dev/null || true; done
    [[ -z $monitor_pid ]] || kill -INT "$monitor_pid" 2>/dev/null || true
    [[ -z $diagnostic_pid ]] || kill -TERM "$diagnostic_pid" 2>/dev/null || true
    [[ -z $command_probe_pid ]] || kill -TERM "$command_probe_pid" 2>/dev/null || true
    [[ -z $scan_pid ]] || kill -TERM "$scan_pid" 2>/dev/null || true
    [[ -z $scan_pid ]] || wait "$scan_pid" 2>/dev/null || true
    [[ -z $perception_pid ]] || kill -TERM "$perception_pid" 2>/dev/null || true
    [[ -z $perception_pid ]] || wait "$perception_pid" 2>/dev/null || true
    [[ -z $authority_pid ]] || kill -INT "$authority_pid" 2>/dev/null || true
    [[ -z $rviz_pid ]] || kill -TERM -- "-$rviz_pid" 2>/dev/null || true
    # The shared monitor is detached; stop only the worker this session recorded.
    [[ -z $monitor_launcher_pid ]] || kill -TERM "$monitor_launcher_pid" 2>/dev/null || true
    if [[ -f $temp_dir/monitor-ready.json ]]; then
        python3 -c 'import sys; sys.path.insert(0, sys.argv[1]); from simulation_process import signal_record; signal_record(sys.argv[2])' \
            "$PROJECT_ROOT/scripts/remote" "$temp_dir/monitor-ready.json" 2>/dev/null || true
    fi
    # Stop the Gazebo update loop through transport before delivering signals.
    # Calling Stop() from a signal handler can race rendering sensor teardown.
    if [[ -n $sim_pid ]] && kill -0 "$sim_pid" 2>/dev/null; then
        event '请求 Gazebo 自身停止接口，等待传感器与更新线程退出'
        timeout 5s gz service -s /server_control --reqtype gz.msgs.ServerControl \
            --reptype gz.msgs.Boolean --timeout 3000 --req 'stop: true' \
            >"$temp_dir/gazebo-stop.log" 2>&1 || true
        sleep 2
    fi
    for pid in "$explore_pid" "$nav_pid" "$joint_pid" "$sim_pid"; do
        [[ -z $pid ]] || kill -INT -- "-$pid" 2>/dev/null || true
    done
    for _ in {1..30}; do
        alive=false
        for pid in "$explore_pid" "$nav_pid" "$joint_pid" "$sim_pid"; do
            if [[ -n $pid ]] && kill -0 "$pid" 2>/dev/null; then alive=true; fi
        done
        $alive || break
        sleep .2
    done
    for pid in "$explore_pid" "$nav_pid" "$joint_pid" "$sim_pid"; do
        [[ -z $pid ]] || kill -TERM -- "-$pid" 2>/dev/null || true
    done
    if grep -Eq 'Segmentation fault|exit code (139|-11)' "$temp_dir/sim.log"; then
        event '仿真进程发生段错误：测试标记为失败，请查 sim.log 与崩溃转储'
        [[ $result -ne 0 ]] || result=1
    fi
    [[ -z $monitor_pid ]] || kill -TERM "$monitor_pid" 2>/dev/null || true
    touch "$temp_dir/stream.stop"
    wait "$tail_pid" 2>/dev/null || true
    rm -f -- "$registration"
    printf '%s\n' "$result" > "$temp_dir/exit-code.txt"
    exit "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
event "启动测试：ROS 域 $ROS_DOMAIN_ID，场地 $arena，轮廓 $profile；所有原始输出实时保存"
# Use the installed native GUI plugin configuration; change only the view.
world_source="$sim_dir/worlds/empty.sdf"
[[ $arena != competition && $arena != rooms ]] || world_source="$sim_dir/worlds/competition_rooms.sdf"
[[ $arena != midterm ]] || world_source="$sim_dir/worlds/midterm.sdf"
[[ $arena != obstacle_rooms ]] || world_source="$sim_dir/worlds/obstacle_rooms.sdf"
room_args=()
if [[ $arena == rooms ]]; then
    room_args=("$PROJECT_ROOT/config/arenas/obstacles_rooms.yaml")
fi
python3 "$PROJECT_ROOT/src/edgeai_simulation/tools/prepare_observation_world.py" "$world_source" "$temp_dir/observation.sdf" \
    "$EDGEAI_GZ_GUI_CONFIG" "$camera_pose" "${room_args[@]}"
arena_args+=("world_file:=$temp_dir/observation.sdf")
simulation_slam=true
[[ $joint_mapping != true ]] || simulation_slam=false
if [[ $navigation_test == true ]]; then
    simulation_slam=false
    python3 - "$sim_dir" "$targets_config" "$temp_dir" <<'TRUTH_MAP'
import importlib.util,sys
from pathlib import Path
share,targets,directory=map(Path,sys.argv[1:])
spec=importlib.util.spec_from_file_location('support',share/'launch/simulation_support.py')
support=importlib.util.module_from_spec(spec);spec.loader.exec_module(support)
support.make_world(share,targets,directory/'truth-world.sdf',directory/'observation.sdf')
TRUTH_MAP
    python3 "$sim_dir/tools/generate_navigation_truth_map.py" "$temp_dir/truth-world.sdf" "$temp_dir/map"
    arena_args+=('navigation_test:=true' "map_file:=$temp_dir/map.yaml")
    event '真值导航测试：加载真实碰撞地图和仿真定位，禁用SLAM；map坐标与仿真world一致'
fi
python3 -u "$PROJECT_ROOT/scripts/ros/monitor_ros.py" >"$temp_dir/rosout.log" 2>&1 9>&- &
monitor_pid=$!
if [[ ${EDGEAI_RUNTIME_PROFILE:-debug} != performance ]]; then
python3 -u "$PROJECT_ROOT/scripts/ros/navigation_diagnostics.py" --ros-args \
    -p use_sim_time:=true -p "static_map:=$navigation_test" -p "cooperative:=$cooperative" -p "log_directory:=$temp_dir" >"$temp_dir/alignment.log" 2>&1 9>&- &
diagnostic_pid=$!
else
    event 'Performance profile: detailed navigation diagnostics disabled; task events and ground-truth audit retained'
fi

export EDGEAI_TRUTH_DIRECTORY="$temp_dir"
fleet_args=("robot_count:=$robot_count")
cameras=$mapping_robot_names
perception_args+=(-p "camera_robots:=$cameras")
# The mission node starts early to capture the mapping-start relative reference.
# The shell owns infrastructure; stage_manager owns requested robot profiles.
mission_enabled=true
if [[ $navigation_test == true || ${EDGEAI_TURN_TEST:-false} == true || ${EDGEAI_RECOVERY_TEST:-false} == true ]]; then
    mission_enabled=false
fi
if [[ $mission_enabled == true ]]; then
    simulation_slam=false
    mission_rescue=${EDGEAI_RESCUE_CONFIG:-$mission_config_dir/single_rescue.yaml}
    python3 "$PROJECT_ROOT/src/edgeai_mission/scripts/prepare_mission.py" \
        --root "$PROJECT_ROOT" --directory "$temp_dir" --rescue "$mission_rescue" \
        --map "${map_basename:-$temp_dir/map}" --duration "$duration" --backend "$backend" \
        --cooperative "$cooperative" --rescue-enabled "${EDGEAI_RESCUE:-true}" \
        --robots-file "$robots_file" --robot-count "$robot_count" --targets-file "$targets_config"
    target_types=$(python3 -c 'import json,sys; rows=json.load(open(sys.argv[1]))["required_targets"]; print(",".join(str(t["id"])+":"+t["type"] for t in rows))' "$temp_dir/mission-runtime.json")
    arena_args+=("spawn_perturbation_file:=$temp_dir/initial-pose-perturbation.json")
    EDGEAI_DEPLOYMENT_MODE=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["deployment"]["mode"])' "$temp_dir/mission-runtime.json")
    export EDGEAI_DEPLOYMENT_MODE
    # Sensor adapters and agents must use the same per-robot DDS ownership.
    EDGEAI_ROBOT_DOMAINS=$(python3 -c 'import json,sys; print(json.dumps(json.load(open(sys.argv[1]))["deployment"]["robot_domains"]))' "$temp_dir/mission-runtime.json")
    export EDGEAI_ROBOT_DOMAINS
    ROS_DOMAIN_ID=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1]))["deployment"]; print(next(iter(d["robot_domains"].values())))' "$temp_dir/mission-runtime.json")
    export ROS_DOMAIN_ID
    perception_args+=(-p "target_types:=$target_types")
    if [[ ${EDGEAI_DEPLOYMENT_MODE:-centralized} == distributed ]]; then
        for robot in ${EDGEAI_ROBOT_NAMES//,/ }; do
            python3 -u "$PROJECT_ROOT/scripts/deployment/runtime.py" robot \
                --config "$temp_dir/mission-runtime.json" --robot "$robot" \
                --directory "$temp_dir/agents/$robot/$(basename "$temp_dir")" \
                >"$temp_dir/$robot-agent.log" 2>&1 9>&- &
            robot_agent_pids+=("$!")
        done
    fi
    python3 -u "$PROJECT_ROOT/scripts/remote/session_client.py" \
        --config "$temp_dir/mission-runtime.json" --domain "$ROS_DOMAIN_ID" \
        --remote-domain "$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["deployment"]["coordinator_domain"])' "$temp_dir/mission-runtime.json")" \
        >"$temp_dir/edge-session.log" 2>&1 9>&- &
    mission_pid=$!
    event '固定规则任务树已启动；阶段调度与结果见 mission.log / mission-result.json'
fi
setsid ros2 launch edgeai_simulation simulation_real.launch.py \
    "${fleet_args[@]}" gui:="$gui" headless_rendering:="${EDGEAI_HEADLESS_RENDERING:-false}" rviz:=false slam:="$simulation_slam" depth_obstacles:="$depth_obstacles" "${arena_args[@]}" >"$temp_dir/sim.log" 2>&1 9>&- &
sim_pid=$!
if [[ $mission_enabled != true ]]; then
setsid ros2 launch edgeai_navigation managed_navigation.launch.py use_sim_time:=true \
    params_file:="$nav_config" mppi_invert_linear:="${EDGEAI_MPPI_INVERT_LINEAR:-false}" >"$temp_dir/nav.log" 2>&1 9>&- &
nav_pid=$!
if [[ $joint_mapping == true ]]; then
    setsid ros2 launch edgeai_mission joint_mapping_mission.launch.py "directory:=$temp_dir" \
        >"$temp_dir/joint-mapping.log" 2>&1 9>&- &
    joint_pid=$!
fi
if [[ ${EDGEAI_MPPI_INVERT_LINEAR:-false} == true ]]; then
    [[ $controller == mppi && ${EDGEAI_TURN_TEST:-false} == true ]] || exit 2
    python3 -u "$PROJECT_ROOT/tests/exploration/mppi_command_probe.py" --ros-args \
        -p use_sim_time:=true >"$temp_dir/mppi-command-probe.jsonl" 2>&1 9>&- &
    command_probe_pid=$!
    event '实验：仅 MPPI 线速度取反，恢复动作不变；碰撞监控保留'
fi
authority_mode=STOPPED
[[ $navigation_test != true ]] || authority_mode=MANUAL
[[ ${EDGEAI_SCAN360:-false} != true ]] || authority_mode=STOPPED
[[ ${EDGEAI_TURN_TEST:-false} != true ]] || authority_mode=MANUAL
[[ ${EDGEAI_RECOVERY_TEST:-false} != true ]] || authority_mode=MANUAL
[[ $joint_mapping != true ]] || authority_mode=STOPPED
python3 -u "$PROJECT_ROOT/src/edgeai_navigation/scripts/navigation_authority.py" --directory "$temp_dir" \
    --mode "$authority_mode" --tree "$config_dir/behavior_trees/navigate_with_recovery.xml" \
    --ros-args -r __ns:=/robot1 -p use_sim_time:=true >"$temp_dir/authority.log" 2>&1 9>&- &
authority_pid=$!
if [[ ${EDGEAI_TARGET_SEARCH:-true} == true ]]; then
    if [[ ${EDGEAI_DISABLE_RGBD_CAMERA:-false} == true ]]; then
        echo 'Target search requires RGB-D camera; unset EDGEAI_DISABLE_RGBD_CAMERA or disable EDGEAI_TARGET_SEARCH.' >&2
        exit 2
    fi
    python3 -u "$PROJECT_ROOT/src/edgeai_perception/scripts/aruco_targets.py" \
        --suspect-config "$PROJECT_ROOT/src/edgeai_perception/config/suspect_targets.yaml" \
        --suspect-navigation-config "$nav_config" \
        --suspect-panel-size "$suspect_panel_size" --ros-args \
        --params-file "$PROJECT_ROOT/src/edgeai_perception/config/aruco_targets.yaml" \
        "${perception_args[@]}" \
        -p "output_directory:=$temp_dir" >"$temp_dir/perception.log" 2>&1 9>&- &
    perception_pid=$!
    event '目标寻找已启动：ArUco图像检测、多帧确认和地图定位；详见 perception.log、targets.json'
fi
fi
if [[ $rviz == true ]]; then
    if [[ $mission_enabled == true ]]; then
        python3 "$PROJECT_ROOT/scripts/deployment/prepare_monitor.py" --directory "$temp_dir"
        # Same detached monitor entry as remote simulation and physical missions:
        # it waits for monitor-ready.json and reports failure instead of hiding it.
        r1_host=$(python3 "$PROJECT_ROOT/scripts/deployment/deployment_settings.py" get r1.host)
        powershell=$(command -v powershell.exe || echo /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe)
        if [[ -x $powershell ]] && command -v wslpath >/dev/null && [[ ${EDGEAI_MONITOR_DESKTOP:-} != linux ]]; then
            # WSL: Windows-hosted RViz, activity and Task 2B windows.
            (
                if "$powershell" -NoProfile -ExecutionPolicy Bypass -File "$(wslpath -w "$PROJECT_ROOT/Start-Mission-Monitor.ps1")" \
                    -SessionDirectory "$(wslpath -w "$temp_dir")" -Distro "${WSL_DISTRO_NAME:-Ubuntu-24.04}" \
                    -R1Address "$r1_host" -Prepared; then
                    event '监控界面已打开：RViz、任务日志与指令窗口'
                else
                    event '监控界面未能打开，任务继续运行；详见 monitor.log 与 monitor-worker-error.log'
                fi
            ) >"$temp_dir/monitor.log" 2>&1 9>&- &
        else
            # Native Linux: the same monitor worker opens RViz and Linux terminal windows.
            (
                ready="$temp_dir/monitor-ready.json"
                rm -f "$ready"
                python3 "$PROJECT_ROOT/scripts/remote/fleet_monitor.py" --directory "$temp_dir" \
                    --host "$r1_host" --ready-file "$ready" \
                    >"$temp_dir/monitor-worker.log" 2>"$temp_dir/monitor-worker-error.log" &
                worker=$!
                for _ in $(seq 1 120); do
                    [[ -f $ready ]] && break
                    kill -0 "$worker" 2>/dev/null || break
                    sleep 0.5
                done
                if [[ -f $ready ]] && grep -q '"status": "ready"' "$ready"; then
                    event '监控界面已打开：RViz、任务日志与指令窗口'
                else
                    event '监控界面未能打开，任务继续运行；详见 monitor.log 与 monitor-worker-error.log'
                fi
                wait "$worker"
            ) >"$temp_dir/monitor.log" 2>&1 9>&- &
        fi
        monitor_launcher_pid=$!
    else
    rviz_config="$exploration_dir/rviz/exploration.rviz"
    # Generate all modes so the depth display follows the actual runtime switch.
    if [[ -f $nav_config ]]; then
        python3 "$PROJECT_ROOT/scripts/ros/prepare_session_rviz.py" "$rviz_config" "$temp_dir/navigation-test.rviz" "$navigation_test" "$controller" "$nav_config"
        rviz_config="$temp_dir/navigation-test.rviz"
    fi
    setsid ros2 run rviz2 rviz2 -d "$rviz_config" \
        --ros-args -p use_sim_time:=true >"$temp_dir/rviz.log" 2>&1 9>&- &
    rviz_pid=$!
    fi
fi
ready=false
for _ in {1..150}; do
    if ! kill -0 "$sim_pid" 2>/dev/null || ! kill -0 "${nav_pid:-$mission_pid}" 2>/dev/null; then break; fi
    if [[ $mission_enabled == true ]]; then
        if [[ -f $temp_dir/ready ]]; then ready=true; break; fi
        sleep 1
        continue
    fi
    if timeout 3s ros2 lifecycle get /robot1/bt_navigator 2>/dev/null | grep -q '^active '; then
        ready=true
        break
    fi
    sleep 1
done
if [[ -n $perception_pid ]] && ! kill -0 "$perception_pid" 2>/dev/null; then
    echo 'Target perception process exited; inspect perception.log.' >&2
    exit 1
fi
if ! $ready; then
    echo 'Nav2 did not become active. Recent simulator and navigation output:' >&2
    event '启动失败：Nav2 未进入 active 状态，请查看 sim.log 和 nav.log'
    tail -n 35 "$temp_dir/sim.log" >&2
    tail -n 80 "$temp_dir/nav.log" >&2
    exit 1
fi
if [[ $joint_mapping == true && $mission_enabled != true ]]; then
    python3 "$PROJECT_ROOT/scripts/ros/wait_mapping_runtime.py" "$temp_dir" \
        >"$temp_dir/joint-startup.log" 2>&1 || { cat "$temp_dir/joint-startup.log" >&2; exit 1; }
fi
if [[ $navigation_test == true && ${EDGEAI_TURN_TEST:-false} != true ]]; then
    event '真值地图已就绪：使用RViz的2D Goal Pose手动选点；默认只要求位置，可勾选终点朝向'
elif [[ ${EDGEAI_RECOVERY_TEST:-false} == true ]]; then
    event 'Nav2 已就绪，开始原生恢复故障注入检查；本轮不启动探索器'
elif [[ ${EDGEAI_TURN_TEST:-false} == true ]]; then
    event "Nav2 已就绪，开始基础运动检查：${EDGEAI_MOTION_TEST:-turn}；本轮不启动探索器"
elif [[ ${EDGEAI_SCAN360:-false} == true ]]; then
    event 'Nav2 已就绪，等待启动360度观察任务'
else
    event 'Nav2 已就绪，开始自主探索'
fi
touch "$temp_dir/ready"
if [[ ${EDGEAI_SCAN360:-false} == true ]]; then
    event '执行启动360度观察任务；目标检测继续运行，扫描结束后开始探索'
    python3 -u "$PROJECT_ROOT/src/edgeai_perception/scripts/scan360.py" \
        --ros-args -p use_sim_time:=true -p "output_file:=$temp_dir/scan360-result.json" \
        >"$temp_dir/scan360.log" 2>&1 9>&- &
    scan_pid=$!
    wait "$scan_pid"
    scan_pid=''
fi
if [[ $mission_enabled == true ]]; then
    : # Mapping/navigation/perception/explorer processes belong to the local runtime.
elif [[ $navigation_test == true && ${EDGEAI_TURN_TEST:-false} != true ]]; then
    setsid sleep "$duration" &
elif [[ ${EDGEAI_RECOVERY_TEST:-false} == true ]]; then
    setsid python3 -u "$PROJECT_ROOT/tests/exploration/navigation_recovery_check.py" \
        --output "$temp_dir/recovery-result.json" --ros-args -p use_sim_time:=true >"$temp_dir/explore.log" 2>&1 9>&- &
elif [[ ${EDGEAI_TURN_TEST:-false} == true ]]; then
    motion_check="$PROJECT_ROOT/tests/exploration/navigation_turn_check.py"
    [[ ${EDGEAI_MOTION_TEST:-turn} != points ]] || motion_check="$PROJECT_ROOT/tests/exploration/navigation_point_check.py"
    setsid python3 -u "$motion_check" \
        --output "$temp_dir/turn-result.json" --ros-args -p use_sim_time:=true >"$temp_dir/explore.log" 2>&1 9>&- &
else
    export EDGEAI_FRONTIER_DIAGNOSTICS_DIR="$temp_dir/frontier-diagnostics"
    event '协调策略：按 nav2-runtime.yaml 的进展距离和等待时间判断停滞；清图后后退、受阻则旋转，探索器等待最终结果后再选目标'
    frontier_params="$temp_dir/robot1-frontier-runtime.yaml"
    frontier_remaps=(-r __ns:=/robot1)
    if [[ $joint_mapping == true ]]; then
        frontier_params="$temp_dir/robot1/frontier-runtime.yaml"
        frontier_remaps=(-r __ns:=/robot1 -r /explore/available_frontiers:=/robot1/explore/available_frontiers)
    fi
    setsid ros2 run frontier_exploration_ros2 frontier_explorer --ros-args \
        --params-file "$frontier_params" "${frontier_remaps[@]}" >"$temp_dir/explore.log" 2>&1 9>&- &

fi
if [[ $mission_enabled != true ]]; then explore_pid=$!; fi
# Only OS process supervision remains here. The coordinator selects all mission stages.
rescue_status=0
if [[ $mission_enabled == true ]]; then
    python3 - "$temp_dir/mission-processes.json" "$sim_pid" "$nav_pid" "$authority_pid" "$explore_pid" "$joint_pid" <<'PROCESS_IDENTITIES'
import json,sys
from pathlib import Path
record={}
for name,pid in zip(('simulator','navigation','authority','explorer','joint_mapping'),sys.argv[2:]):
    if not pid:continue
    record[name]=dict(pid=int(pid),start_ticks=Path('/proc/'+pid+'/stat').read_text().split()[21])
p=Path(sys.argv[1]);tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(record));tmp.replace(p)
PROCESS_IDENTITIES
    wait "$mission_pid" || rescue_status=$?
    mission_pid=''
    event "任务行为树结束，退出码 $rescue_status；开始截图与地图评估"
else
    # Isolated motion/manual tests retain their own bounded test drivers.
    start=$SECONDS
    while (( SECONDS-start < duration )); do
        if ! kill -0 "$sim_pid" 2>/dev/null || ! kill -0 "$nav_pid" 2>/dev/null || ! kill -0 "$authority_pid" 2>/dev/null; then
            event '必要进程提前退出，测试失败'; exit 1
        fi
        if ! kill -0 "$explore_pid" 2>/dev/null; then break; fi
        sleep 1
    done
fi
touch "$temp_dir/stopping"
timeout 5s ros2 service call /robot1/navigation_authority/stop std_srvs/srv/Trigger '{}' \
    >"$temp_dir/authority-stop.log" 2>&1 || true
kill -INT -- "-$explore_pid" 2>/dev/null || true
kill -INT -- "-$nav_pid" 2>/dev/null || true
timeout 5s ros2 topic pub --once /robot1/cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0}, angular: {z: 0.0}}' >/dev/null 2>&1 || true
touch "$temp_dir/final-capture"
# The Windows observer acknowledges both captures before GUI processes exit.
if [[ ${EDGEAI_CAPTURE_ACK:-false} == true ]]; then
    for _ in {1..30}; do
        [[ ! -f "$temp_dir/capture-finished" ]] || break
        sleep 1
    done
    [[ -f "$temp_dir/capture-finished" ]] || event '最终截图等待超时，详见 screenshots/capture.log'
fi
for _ in {1..20}; do
    kill -0 "$nav_pid" 2>/dev/null || break
    sleep .1
done
kill -TERM -- "-$nav_pid" 2>/dev/null || true
timeout 5s ros2 topic pub --once /robot1/cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0}, angular: {z: 0.0}}' >/dev/null 2>&1 || true
if [[ -n $map_basename && $navigation_test != true ]]; then
    mkdir -p "$(dirname "$map_basename")"
    if [[ ! -f "$temp_dir/task1-output.json" ]]; then
        timeout 25s ros2 run nav2_map_server map_saver_cli -f "$map_basename" --ros-args -p use_sim_time:=true >"$temp_dir/map-save.log" 2>&1
        python3 "$PROJECT_ROOT/src/edgeai_mission/scripts/export_handover.py" "$temp_dir" "$map_basename.yaml"
    fi
    if [[ $arena == competition ]]; then
        python3 "$PROJECT_ROOT/tests/exploration/evaluate_arena_map.py" "$map_basename.yaml" "$sim_dir/worlds/competition_rooms.sdf" | tee "$temp_dir/evaluation.log"
    elif [[ $arena == simple ]]; then
        python3 "$PROJECT_ROOT/tests/exploration/evaluate_exploration_map.py" "$map_basename.yaml" | tee "$temp_dir/evaluation.log"
    else
        echo "Map saved for $arena; fixed-start coverage evaluator is not applicable." | tee "$temp_dir/evaluation.log"
    fi
fi
# Goal changes and failures have already been reported by the event stream.
if [[ ${EDGEAI_TURN_TEST:-false} == true || ${EDGEAI_RECOVERY_TEST:-false} == true ]]; then
    test_result="$temp_dir/turn-result.json"
    [[ ${EDGEAI_RECOVERY_TEST:-false} != true ]] || test_result="$temp_dir/recovery-result.json"
    python3 - "$test_result" <<'PY'
import json, pathlib, sys
p = pathlib.Path(sys.argv[1])
sys.exit(0 if p.exists() and json.loads(p.read_text()).get('success') else 1)
PY
fi

[[ $rescue_status -eq 0 ]] || exit "$rescue_status"
