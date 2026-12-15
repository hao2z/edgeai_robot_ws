#!/usr/bin/env bash
# Install a pinned standalone binary in the user's cache; no system changes.
set -euo pipefail
destination=${1:?usage: install-bridge.sh destination [version]}
version=${2:-1.10.2}
[[ $version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || exit 2
python3 - "$destination" "$version" <<'PY'
import hashlib
import io
from pathlib import Path
import sys
import urllib.request
import zipfile

destination, version = Path(sys.argv[1]), sys.argv[2]
binary = destination/'zenoh-bridge-ros2dds'
if binary.is_file():
    import subprocess
    installed=subprocess.run([str(binary),'--version'],capture_output=True,text=True)
    if installed.returncode==0 and version in installed.stdout:
        print('Bridge '+version+' already installed')
        raise SystemExit(0)
asset = f'zenoh-plugin-ros2dds-{version}-x86_64-unknown-linux-gnu-standalone.zip'
url = f'https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/{version}/{asset}'
with urllib.request.urlopen(url, timeout=60) as response:
    archive = response.read()
with zipfile.ZipFile(io.BytesIO(archive)) as package:
    entries = [n for n in package.namelist() if Path(n).name == 'zenoh-bridge-ros2dds']
    if len(entries) != 1:
        raise RuntimeError('Release must contain exactly one bridge executable')
    data = package.read(entries[0])
destination.mkdir(parents=True, exist_ok=True)
binary = destination/'zenoh-bridge-ros2dds'
temporary = binary.with_suffix('.install')
temporary.write_bytes(data)
temporary.chmod(0o755)
temporary.replace(binary)
print(f'Installed bridge {version}; SHA256 {hashlib.sha256(data).hexdigest()}')
PY
