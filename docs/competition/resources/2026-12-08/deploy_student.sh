#!/usr/bin/env bash
set -Eeuo pipefail

# Deploy one ROS 2 ament_python package without altering the shared Pixi environment.
# Usage: ./deploy_student.sh /absolute/path/to/package

BASE="$HOME/dd2419_ws"
PIXI="$BASE/.pixi/envs/default"
WS="$HOME/student_ws"
SRC="$WS/src"
INSTALL="$WS/install"

fail() { echo "ERROR: $*" >&2; exit 1; }
[[ $# -eq 1 ]] || fail "Usage: $0 /path/to/ament_python_package"
[[ -f "$BASE/pixi.toml" && -x "$PIXI/bin/python" && -x "$PIXI/bin/ros2" ]] || fail "Shared Pixi ROS 2 environment not found"
[[ ! -e "$WS" && ! -L "$WS" ]] || fail "$WS already exists: clean up the previous team first"

PACKAGE_DIR="$(realpath -e -- "$1")" || fail "Cannot resolve package path"
[[ -d "$PACKAGE_DIR" && -f "$PACKAGE_DIR/package.xml" && -f "$PACKAGE_DIR/setup.py" ]] || fail "Expected package.xml and setup.py in the package directory"

# Read ROS package metadata with the existing Pixi Python, not system Python.
PKG="$($PIXI/bin/python - "$PACKAGE_DIR/package.xml" <<'PY'
import re, sys, xml.etree.ElementTree as ET
root = ET.parse(sys.argv[1]).getroot()
name = (root.findtext('name') or '').strip()
type_ = (root.findtext('./export/build_type') or '').strip()
if not re.fullmatch(r'[a-z][a-z0-9_]*', name):
    sys.exit('Invalid ROS package name')
if type_ != 'ament_python':
    sys.exit('Only ament_python packages are supported by this validated workflow')
print(name)
PY
)" || fail "Invalid or unsupported ROS package metadata"

# Validate that ROS 2 resource-index and console script packaging exist.
[[ -f "$PACKAGE_DIR/resource/$PKG" ]] || fail "Missing resource/$PKG"
[[ -f "$PACKAGE_DIR/$PKG/__init__.py" ]] || fail "Missing Python package $PKG/__init__.py"

mkdir -p -- "$SRC" "$INSTALL"
trap 'echo "Installation failed. Temporary files remain at $WS; inspect, then use cleanup_student.sh." >&2' ERR
cp -a -- "$PACKAGE_DIR" "$SRC/$PKG"
cd -- "$SRC/$PKG"

PYVER="$($PIXI/bin/python -c 'import sys; print(f"python{sys.version_info.major}.{sys.version_info.minor}")')"
SITE="$INSTALL/lib/$PYVER/site-packages"

"$PIXI/bin/python" setup.py install \
  --prefix="$INSTALL" \
  --install-lib="$SITE" \
  --install-scripts="$INSTALL/lib/$PKG" \
  --single-version-externally-managed \
  --record="$WS/installed_files.txt" \
  > "$WS/deploy.log" 2>&1 || { tail -n 35 "$WS/deploy.log" >&2; fail "Installation failed; see $WS/deploy.log"; }

# Generated shell environment; it only affects shells that explicitly source it.
DOMAIN="$($PIXI/bin/python - "$BASE/pixi.toml" <<'PY'
import sys, tomllib
with open(sys.argv[1], 'rb') as f: data=tomllib.load(f)
print(data.get('activation', {}).get('env', {}).get('ROS_DOMAIN_ID', ''))
PY
)"
{
  printf '# Source from a NEW shell: source %q\n' "$WS/env.sh"
  printf 'export PATH=%q:"$PATH"\n' "$PIXI/bin"
  printf 'export AMENT_PREFIX_PATH=%q:%q${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}\n' "$INSTALL" "$PIXI"
  printf 'export PYTHONPATH=%q:%q${PYTHONPATH:+:$PYTHONPATH}\n' "$SITE" "$PIXI/lib/$PYVER/site-packages"
  printf 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n'
  if [[ -n "$DOMAIN" ]]; then printf 'export ROS_DOMAIN_ID=%q\n' "$DOMAIN"; fi
} > "$WS/env.sh"

# Confirm ament resource-index visibility without starting the student node.
AMENT_PREFIX_PATH="$INSTALL:$PIXI" "$PIXI/bin/ros2" pkg prefix "$PKG" \
  > "$WS/package_prefix.txt" || fail "Package installed but ROS 2 could not discover it"

printf 'Deployment successful: %s\n' "$PKG"
printf 'Installation: %s\n' "$INSTALL"
printf 'To run in a new shell:\n  source %q\n  ros2 run %q <console_script_name>\n' "$WS/env.sh" "$PKG"
printf 'Find console_script_name in: %s/setup.py\n' "$SRC/$PKG"
