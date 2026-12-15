#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
# Build coordinator, interfaces and runtime package; do not pull navigation/simulator trees.
stage=${EDGEAI_BUILD_ROOT:?}/coordinator-source
rm -f "$EDGEAI_BUILD_ROOT/coordinator-build.ok"
python3 - "$root" "$stage" <<'PY'
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET
root, stage = map(Path, sys.argv[1:])
package = stage/'edgeai_mission'
stage.mkdir(parents=True, exist_ok=True)
if package.exists():
    shutil.rmtree(package)
shutil.copytree(root/'src/edgeai_mission', package, ignore=shutil.ignore_patterns('__pycache__'))
for name in ('edgeai_interfaces', 'edgeai_runtime', 'edgeai_mapping_msgs'):
    target = stage/name
    if target.exists(): shutil.rmtree(target)
    shutil.copytree(root/'src'/name, target, ignore=shutil.ignore_patterns('__pycache__'))
# This is a generated build input, not a second editable source tree. Local
# executors satisfy these runtime dependencies through each robot's bridge.
manifest = package/'package.xml'
tree = ET.parse(manifest)
for dependency in list(tree.getroot().findall('exec_depend')):
    if dependency.text.startswith('edgeai_') or dependency.text == 'slam_toolbox':
        tree.getroot().remove(dependency)
tree.write(manifest, encoding='utf-8', xml_declaration=True)
PY
bash "$root/scripts/setup/build-workspace.sh" --base-paths "$stage" --packages-select edgeai_interfaces edgeai_runtime edgeai_mapping_msgs edgeai_mission \
    --cmake-args -DBUILD_TESTING=OFF
source /opt/ros/jazzy/setup.bash
source "$EDGEAI_BUILD_ROOT/install/local_setup.bash"
python3 - "$root" <<'PY'
import importlib
from pathlib import Path
import sys
root = Path(sys.argv[1])
for relative in ('src/edgeai_mission/scripts', 'src/edgeai_mission',
                 'src/edgeai_runtime', 'src/edgeai_mapping', 'src/edgeai_navigation', 'src/edgeai_exploration'):
    sys.path.insert(0, str(root/relative))
# Import every task module, including branches loaded lazily by task_units.
# These imports define classes/functions only; no ROS nodes or tasks are started.
modules = ['stage_manager', 'task_units', 'rescue_success_log', 'PIL.Image', 'numpy', 'yaml',
           'cv2', 'cv_bridge', 'edgeai_mapping_msgs.msg', 'slam_toolbox.srv']
for relative, package in (('src/edgeai_mission/edgeai_tasks', 'edgeai_tasks'),
                          ('src/edgeai_navigation/edgeai_nav', 'edgeai_nav'),
                          ('src/edgeai_exploration/edgeai_search', 'edgeai_search')):
    modules.extend(package+'.'+path.stem for path in sorted((root/relative).glob('*.py'))
                   if path.stem != '__init__')
for name in modules:
    importlib.import_module(name)
print(f'Coordinator runtime imports OK ({len(modules)} modules)')
PY
touch "$EDGEAI_BUILD_ROOT/coordinator-build.ok"
