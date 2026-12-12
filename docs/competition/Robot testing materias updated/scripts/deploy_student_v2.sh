#!/usr/bin/env bash
# Tested scope: one ordinary ament_python package per clean student code workspace.
set -Eeuo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/student_v2_common.sh"
WS="$STUDENT_WS"
PIXI="$STUDENT_ENV"
SRC="$WS/src"
INSTALL="$WS/install"
[[ $# -eq 1 ]] || fail "Usage: $0 /path/to/ament_python_package"
[[ -d "$WS" && ! -L "$WS" ]] || fail "Invalid student workspace"
[[ -x "$PIXI/bin/python" && -x "$PIXI/bin/ros2" ]] || fail "Student Pixi environment not installed"
[[ ! -e "$INSTALL" && ! -L "$INSTALL" ]] || fail "Existing installation found; refusing to overwrite"
PACKAGE_DIR="$(realpath -e -- "$1")" || fail "Invalid package path"
[[ -f "$PACKAGE_DIR/package.xml" && -f "$PACKAGE_DIR/setup.py" ]] || fail "Missing package.xml or setup.py"
case "$PACKAGE_DIR" in
  "$WS"|"$WS/"*|"$BASE_WS"|"$BASE_WS/"*) fail "Original package must be outside student_ws and dd2419_ws" ;;
esac
PKG="$("$PIXI/bin/python" - "$PACKAGE_DIR/package.xml" <<'PY'
import re, sys, xml.etree.ElementTree as ET
root = ET.parse(sys.argv[1]).getroot()
name = (root.findtext('name') or '').strip()
kind = (root.findtext('./export/build_type') or '').strip()
if not re.fullmatch(r'[a-z][a-z0-9_]*', name): sys.exit('Invalid ROS package name')
if kind != 'ament_python': sys.exit('Only ament_python packages are supported')
print(name)
PY
)" || fail "Invalid package metadata"
[[ -f "$PACKAGE_DIR/resource/$PKG" ]] || fail "Missing resource/$PKG"
[[ -f "$PACKAGE_DIR/$PKG/__init__.py" ]] || fail "Missing Python package initialization"
mkdir -p -- "$SRC"
[[ ! -e "$SRC/$PKG" && ! -L "$SRC/$PKG" ]] || fail "Package already deployed"
cp -a -- "$PACKAGE_DIR" "$SRC/$PKG"
"$PIXI/bin/python" -m pip install --no-deps --no-build-isolation --prefix="$INSTALL" "$SRC/$PKG" > "$WS/deploy.log" 2>&1 || {
  tail -n 40 "$WS/deploy.log" >&2
  fail "Package installation failed"
}
if [[ -d "$INSTALL/bin" ]]; then
  mkdir -p -- "$INSTALL/lib/$PKG"
  find "$INSTALL/bin" -maxdepth 1 -type f -exec mv -t "$INSTALL/lib/$PKG" -- {} +
  rmdir "$INSTALL/bin" 2>/dev/null || true
fi
PYVER="$("$PIXI/bin/python" -c 'import sys; print(f"python{sys.version_info.major}.{sys.version_info.minor}")')"
SITE="$INSTALL/lib/$PYVER/site-packages"
{
  printf '# Student ROS 2 environment; source in a fresh robot shell\n'
  printf 'export PATH=%q:"$PATH"\n' "$PIXI/bin"
  printf 'export AMENT_PREFIX_PATH=%q:%q\n' "$INSTALL" "$PIXI"
  printf 'export PYTHONPATH=%q\n' "$SITE"
  printf 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n'
  printf 'export ROS_DOMAIN_ID=%s\n' "$ROS_DOMAIN_ID"
  printf 'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET\n'
} > "$WS/env.sh"
env AMENT_PREFIX_PATH="$INSTALL:$PIXI" PYTHONPATH="$SITE" "$PIXI/bin/ros2" pkg prefix "$PKG" > "$WS/package_prefix.txt" || fail "ROS 2 package discovery failed"
printf 'PASS: Student package deployed: %s\nWorkspace: %s\nRun: source %s/env.sh\nThen: ros2 run %s <executable>\n' "$PKG" "$WS" "$WS" "$PKG"
