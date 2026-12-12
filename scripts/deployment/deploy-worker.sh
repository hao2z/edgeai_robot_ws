#!/usr/bin/env bash
set -uo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
deployment_root="$(dirname "$PROJECT_ROOT")"
source_sha="$1"
bash "$PROJECT_ROOT/scripts/deployment/build-robot.sh"
code=$?
python3 - "$deployment_root/deploy-state.json" "$source_sha" "$code" <<'PY'
import json,pathlib,sys,time
path=pathlib.Path(sys.argv[1])
record=json.loads(path.read_text()) if path.exists() else {}
record.update(phase='ready' if sys.argv[3]=='0' else 'failed',exit_code=int(sys.argv[3]),source_sha256=sys.argv[2],finished_at=time.time())
temporary=path.with_suffix('.tmp');temporary.write_text(json.dumps(record));temporary.replace(path)
PY
exit "$code"
