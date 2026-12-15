#!/usr/bin/env python3
"""Local SSH transport for the R1 console. No map, pose or scheduling logic."""
import argparse
import concurrent.futures
import io
import signal
import json
from pathlib import Path
import re
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
CONFIG = Path.home() / '.config/kth-rescue/fleet.json'
API = 'http://127.0.0.1:19096/api/'
SSH = [
    'ssh',
    '-o', 'StrictHostKeyChecking=accept-new',
    '-o', 'ConnectTimeout=8',
    '-o', 'ServerAliveInterval=3',
    '-o', 'ServerAliveCountMax=3',
]
ROBOT_KEY = Path.home() / '.ssh/kth_rescue_robots'
if ROBOT_KEY.is_file():
    SSH.extend(['-i', str(ROBOT_KEY)])
KNOWN_DOMAINS = {
    'bashful': '0',
    'grumpy': '5',
    'happy-wheels': '2',
    'happy': '2',
    'dopey': '3',
}
FALLBACK_PIXI_TOML = """[workspace]
name = "student-robot"
channels = ["https://prefix.dev/conda-forge", "https://prefix.dev/robostack-jazzy"]
platforms = ["linux-64"]

[dependencies]
python = "3.12.*"
pip = "*"
setuptools = "*"
wheel = "*"
ros-jazzy-ros2cli = "*"
ros-jazzy-ros2topic = "*"
ros-jazzy-ros2pkg = "*"
ros-jazzy-ros2run = "*"
ros-jazzy-rclpy = "*"
ros-jazzy-rmw-cyclonedds-cpp = "*"
ros-jazzy-nav-msgs = "*"
ros-jazzy-sensor-msgs = "*"
ros-jazzy-geometry-msgs = "*"
ros-jazzy-slam-toolbox = "==2.8.3"
ros-jazzy-navigation2 = "==1.3.10"
ros-jazzy-nav2-bringup = "==1.3.10"
ros-jazzy-tf2-tools = ">=0.36.18,<0.37"
ros-jazzy-ros2node = ">=0.32.7,<0.33"
ros-jazzy-ros2launch = ">=0.26.10,<0.27"
networkx = ">=3.7,<4"
ros-jazzy-ros2param = ">=0.32.7,<0.33"
ros-jazzy-ros2service = ">=0.32.7,<0.33"
ros-jazzy-ros2lifecycle = ">=0.32.7,<0.33"
ros-jazzy-ros2action = ">=0.32.7,<0.33"

[activation.env]
ROS_DOMAIN_ID = "__DOMAIN__"
RMW_IMPLEMENTATION = "rmw_cyclonedds_cpp"
"""


def hosts(values):
    if not 1 <= len(values) <= 4 or not any(values):
        raise ValueError('Specify one to four SSH destinations in R01 to R04 order.')
    parsed = []
    for value in filter(None, values):
        match = re.fullmatch(
            r'([a-z][a-z0-9_-]*@[a-zA-Z0-9][a-zA-Z0-9.-]*)(?::([0-9]{1,3}))?',
            value,
        )
        if not match or int(match[2] or 0) > 232:
            raise ValueError('Use user@host or user@host:ROS_DOMAIN_ID (0..232).')
        parsed.append(match.groups())
    if len({h.split('@')[1].lower() for h, _ in parsed}) != len(parsed):
        raise ValueError('Each robot needs a distinct host.')

    prelim = []
    used_domains = set()
    for endpoint, explicit_domain in parsed:
        user, host_part = endpoint.split('@', 1)
        domain = explicit_domain
        if domain is None:
            domain = (
                KNOWN_DOMAINS.get(user.lower())
                or KNOWN_DOMAINS.get(host_part.split('.', 1)[0].lower())
            )
        if domain is not None:
            domain = str(int(domain))
            if domain in used_domains:
                raise ValueError(
                    f'Duplicate ROS_DOMAIN_ID {domain}; specify distinct user@host:ROS_DOMAIN_ID.'
                )
            used_domains.add(domain)
        prelim.append([endpoint, domain])

    fallback_pool = (str(d) for d in range(11, 50) if str(d) not in used_domains)
    result = []
    for endpoint, domain in prelim:
        if domain is None:
            domain = next(fallback_pool)
            used_domains.add(domain)
        result.append((endpoint, domain))
    entries = iter(result)
    return [next(entries) if value else None for value in values]


def archive():
    buf = io.BytesIO()
    src = ROOT / 'src/edgeai_autonomy'
    lock_dir = ROOT.parent / 'Robot testing materias updated/locks/bashful'
    with tarfile.open(fileobj=buf, mode='w:gz') as f:
        for path in [*src.glob('edgeai_autonomy/*.py'), *src.glob('config/*.yaml')]:
            f.add(path, arcname=path.relative_to(src))
        if (lock_dir / 'pixi.lock').is_file():
            f.add(lock_dir / 'pixi.lock', arcname='robot_pixi/pixi.lock')
    return buf.getvalue()


def remote(index, domain, run, args, size):
    start_drivers = int(bool(args.drivers or getattr(args, 'restart_drivers', False)))
    restart_drivers = int(bool(getattr(args, 'restart_drivers', False)))
    force_deps = int(bool(args.dependencies))
    pixi_toml = FALLBACK_PIXI_TOML.replace('__DOMAIN__', domain)
    return f"""
set -eu
umask 077
export PATH="$HOME/.pixi/bin:$PATH"
export ROS_DOMAIN_ID="{domain}"
export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
project="$HOME/zyq_field"
work="$project/{run}"
mkdir -p "$project" "$project/deps"
exec 8>"$project/agent.lock"
flock -n 8 || {{ echo 'Another field agent is active on R0{index}' >&2; exit 1; }}
mkdir "$work"
head -c {size} | tar -xzf - -C "$work"

if [ -f "$HOME/student_ws/pixi.toml" ]; then
    ws="$HOME/student_ws"
else
    ws="$project/pixi_ws"
    if [ ! -f "$ws/pixi.toml" ]; then
        echo "R0{index}: ~/student_ws absent; bootstrapping isolated $ws (ROS_DOMAIN_ID={domain})" >&2
        mkdir -p "$ws"
        cat >"$ws/pixi.toml" <<'PIXI_EOF'
{pixi_toml}PIXI_EOF
        if [ -f "$work/robot_pixi/pixi.lock" ]; then
            cp "$work/robot_pixi/pixi.lock" "$ws/pixi.lock"
            ( unset CONDA_OVERRIDE_CUDA; cd "$ws" && pixi install --locked ) >&2
        else
            ( unset CONDA_OVERRIDE_CUDA; cd "$ws" && pixi install ) >&2
        fi
    fi
fi

export PYTHONPATH="$work:$project/deps:$HOME/zyq_${{USER}}_mapping/deps"
check_imports() {{
    ( unset CONDA_OVERRIDE_CUDA; cd "$ws" && pixi run --frozen env ROS_DOMAIN_ID="{domain}" \
        python -c 'from edgeai_autonomy import bashful_mapping, bashful_stage2, guard, detector; assert hasattr(detector.cv2.aruco, "ArucoDetector")' )
}}
if [ {force_deps} = 1 ] || ! check_imports >/dev/null 2>&1; then
    echo "R0{index}: installing Python wheels in $project/deps ..." >&2
    ( unset CONDA_OVERRIDE_CUDA; cd "$ws" && pixi run --frozen python -m pip install --target "$project/deps" \
        --only-binary=:all: 'numpy<2.3' scipy pillow pyyaml opencv-contrib-python-headless ) >&2
fi
check_imports
echo "R0{index} software ready: $work (ws=$ws, ROS_DOMAIN_ID={domain})" >&2

if [ {start_drivers} = 1 ]; then
    if [ {restart_drivers} = 1 ]; then
        pkill --ignore-ancestors -TERM -u "$USER" -f 'robot_start[.]sh|velocity_adapter[.]py|odometry_node|phidgets_motors|sllidar_node|realsense2_camera_node' 2>/dev/null || true
        sleep 2
        fi
fi
if [ {start_drivers} = 1 ] && pgrep --ignore-ancestors -u "$USER" -f 'velocity_adapter[.]py|odometry_node' >/dev/null 2>&1; then
    echo "R0{index}: keeping existing drivers. Checking ROS topics in domain {domain}." >&2
elif [ {start_drivers} = 1 ]; then
    test -d "$HOME/robot_bridge_ws/src" || {{ echo "R0{index}: missing $HOME/robot_bridge_ws/src" >&2; exit 1; }}
    bridge="$work/feedback_bridge"
    mkdir -p "$bridge/scripts" "$work/drivers"
    ln -sfn "$HOME/robot_bridge_ws/src" "$bridge/src"
    cat >"$bridge/scripts/velocity_adapter.py" <<'ADAPTER_EOF'
#!/usr/bin/env python3
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from edgeai_autonomy.bashful_velocity_adapter import main

if __name__ == '__main__':
    main()
ADAPTER_EOF
    chmod +x "$bridge/scripts/velocity_adapter.py"
    (
        export ROS_DOMAIN_ID="{domain}"
        export BRIDGE_WS="$bridge"
        export ROBOT_LOG_DIR="$work/drivers"
        exec "$HOME/robot_startup/robot_start.sh" --all
    ) >"$work/drivers.log" 2>&1 </dev/null &
    launcher=$!
    cleanup_drivers() {{
        pkill -TERM -P "$launcher" 2>/dev/null || true
        kill -TERM "$launcher" 2>/dev/null || true
        wait "$launcher" 2>/dev/null || true
    }}
    trap cleanup_drivers EXIT
    trap 'exit 130' HUP TERM INT
    for _ in $(seq 1 30); do
        if grep -Rqs 'Feedback adapter ready' "$work/drivers" 2>/dev/null; then
            echo "R0{index} closed-loop feedback adapter ready (ROS_DOMAIN_ID={domain})" >&2
            break
        fi
        kill -0 "$launcher" 2>/dev/null || {{ cat "$work/drivers.log" >&2 || true; exit 1; }}
        sleep 0.5
    done
fi

unset CONDA_OVERRIDE_CUDA
cd "$ws"
pixi run --frozen env ROS_DOMAIN_ID="{domain}" RMW_IMPLEMENTATION="rmw_cyclonedds_cpp" \
    python -u -m edgeai_autonomy.field_agent robot_{index} "$work"
"""


def relay(process, index):
    for line in process.stdout:
        if not line.startswith(b'@fleet@'):
            print(f'R0{index}', line.decode(errors='replace').strip(), file=sys.stderr)
            continue
        request = urllib.request.Request(
            API + 'robot',
            data=line[7:],
            headers={'X-Console': '1', 'Content-Type': 'application/json'},
        )
        with urllib.request.urlopen(request, timeout=5) as response:
            reply = response.read()
        process.stdin.write(reply + b'\n')
        process.stdin.flush()
    raise RuntimeError(f'R0{index} disconnected. Check the SSH or robot log.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robots', nargs='*', help='Up to four user@host[:domain] destinations. Use an empty argument for a vacant slot.')
    parser.add_argument('--save', action='store_true', help='Save addresses for next time')
    parser.add_argument('--drivers', action='store_true', help='Auto-build closed-loop feedback_bridge and start hardware drivers')
    parser.add_argument('--restart-drivers', action='store_true', help='Stop any existing robot drivers first, then start closed-loop drivers')
    parser.add_argument('--dependencies', action='store_true', help='Force reinstall of Python wheels in ~/zyq_field/deps')
    parser.add_argument('--check', action='store_true', help='Validate addresses and resolved ROS_DOMAIN_IDs locally without SSH')
    args = parser.parse_args()
    values = args.robots or (json.loads(CONFIG.read_text()) if CONFIG.exists() else [])
    fleet = hosts(values)
    if args.save:
        CONFIG.parent.mkdir(parents=True, exist_ok=True)
        CONFIG.write_text(json.dumps(values, indent=2) + '\n')
    selected = [(index, *entry) for index, entry in enumerate(fleet, 1) if entry]
    if args.check:
        for idx, host, domain in selected:
            print(f'R0{idx}  {host}  ROS_DOMAIN_ID={domain}')
        print(f'{len(selected)} distinct SSH endpoint(s) and ROS domains verified. No connections opened.')
        return
    with urllib.request.urlopen(API + 'view', timeout=3) as response:
        if 'links' not in json.load(response):
            parser.error('Open the updated R1 console and select Real robots first.')
    bundle = archive()
    run = uuid4().hex
    with tempfile.TemporaryDirectory() as tmp, concurrent.futures.ThreadPoolExecutor(4) as pool:
        sessions, agents, futures = [], [], []
        try:
            for index, host, domain in selected:
                print(f'R0{index}  {host}  (ROS_DOMAIN_ID={domain})', flush=True)
                ssh = [*SSH, '-S', f'{tmp}/r{index}']
                if subprocess.run([*ssh, '-M', '-fNT', host]).returncode:
                    print(f'R0{index}: SSH connection failed.', file=sys.stderr, flush=True)
                    continue
                sessions.append((ssh, host))
                # Keep the driver script out of the parent shell's arguments.
                # The organizer launcher checks for existing driver process names.
                script = remote(index, domain, run, args, len(bundle)).encode()
                bootstrap = (
                    'set -eu; umask 077; script=$(mktemp); '
                    "trap 'unlink \"$script\"' EXIT; "
                    f'head -c {len(script)} > "$script"; bash "$script"'
                )
                proc = subprocess.Popen(
                    [*ssh, '-T', host, bootstrap],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                )
                agents.append(proc)
                proc.stdin.write(script)
                proc.stdin.write(bundle)
                proc.stdin.flush()
                futures.append(pool.submit(relay, proc, index))
            print('Check the fleet in Real robots. No stage starts automatically.', flush=True)
            for future in concurrent.futures.as_completed(futures):
                try:
                    future.result()
                except (OSError, RuntimeError) as error:
                    print(error, file=sys.stderr, flush=True)
        finally:
            for proc in agents:
                if proc.poll() is None:
                    proc.stdin.close()
            for proc in agents:
                if proc.poll() is None:
                    try:
                        proc.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
            for ssh, host in sessions:
                subprocess.run([*ssh, '-O', 'exit', host], timeout=6)


if __name__ == '__main__':
    def disconnect(*_):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, disconnect)
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        sys.exit(str(error))
