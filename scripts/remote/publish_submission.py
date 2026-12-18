#!/usr/bin/env python3
"""Copy a sealed stage into the organizer folder on the Edge Container.

The exporter (R1-Coordinator.ps1 SubmissionEnd) seals files as the R1 SSH user inside the
coordinator's mount namespace. The organizer folder is root-only, and sudo there is
namespaced, so this logs in with the organizer-provided root account (password from
EDGEAI_R1_ROOT_PASSWORD or an interactive prompt; never stored in the repository).

Usage: python scripts/remote/publish_submission.py --session S --stage 1 [--team Team3] [--test]
"""
import argparse
import getpass
import os
from pathlib import Path
import re
import shlex
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts/remote'))
from submission_records import FILES  # noqa: E402

sys.path.insert(0, str(ROOT/'scripts/deployment'))
from deployment_settings import r1  # noqa: E402

REMOTE = r'''set -eu
dst="$ROOT/$TEAM/stage_$STAGE"
[ -d "$dst" ] || { echo "Missing organizer folder $dst" >&2; exit 3; }
if [ "$TEST" = 1 ]; then
  f="$dst/.edgeai_write_test_$$"; echo ok > "$f"; [ "$(cat "$f")" = ok ]; rm -f "$f"
  [ ! -e "$f" ]; echo "write test passed: $dst"; exit 0
fi
# Anchor on the python3 process so this bash -c script never matches itself.
pid=$(pgrep -f '^python3 [^ ]*log_service\.py serve' | head -1)
[ -n "$pid" ] || { echo 'log_service.py is not running on R1' >&2; exit 4; }
# Run logs live under the coordinator container's HOME (the R1 SSH user's home).
home=$(tr '\0' '\n' < "/proc/$pid/environ" | sed -n 's/^HOME=//p' | head -1)
src="/proc/$pid/root$home/edgeai-coordinator/run/logs/$SESSION/submission/stage$STAGE"
[ -n "$home" ] && [ -f "$src/manifest.json" ] || { echo "Stage $STAGE of $SESSION is not sealed ($src)" >&2; exit 4; }
for name in $FILES; do
  if [ -f "$src/$name" ]; then install -m 644 "$src/$name" "$dst/$name"; else echo "MISSING $name"; fi
done
for path in "$dst"/* "$dst"/.[!.]*; do
  [ -e "$path" ] || continue
  case " $FILES " in *" $(basename "$path") "*) ;; *) echo "EXTRA (not ours, left untouched): $path";; esac
done
cd "$dst" && ls -l && sha256sum -- * 2>/dev/null || true
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--session')
    parser.add_argument('--stage', type=int, choices=(1, 2, 3), required=True)
    parser.add_argument('--team', help='Override config/competition_submission.yaml team')
    parser.add_argument('--test', action='store_true', help='Only create/read/remove a file in the folder')
    args = parser.parse_args()
    settings = yaml.safe_load((ROOT/'config/competition_submission.yaml').read_text(encoding='utf-8'))
    team = args.team or settings['team']
    if not re.fullmatch(r'Team[1-4]', team):
        raise SystemExit('Team label must be Team1..Team4')
    session = args.session
    if not args.test:
        if not session:
            session = (ROOT/'runtime/latest-session.txt').read_text().strip().replace('\\', '/').rstrip('/').split('/')[-1]
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', session):
            raise SystemExit('Invalid session name')
    import paramiko
    password = os.environ.get('EDGEAI_R1_ROOT_PASSWORD') or getpass.getpass('R1 root password: ')
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(r1(ROOT)['host'], username='root', password=password, timeout=15, allow_agent=False, look_for_keys=False)
    try:
        env = dict(ROOT=settings['submission_root'], TEAM=team, STAGE=str(args.stage), SESSION=session or '',
                   FILES=' '.join(sorted(FILES[args.stage])), TEST='1' if args.test else '0')
        prefix = ' '.join(f'{key}={shlex.quote(value)}' for key, value in env.items())
        _, stdout, stderr = client.exec_command(prefix + ' bash -c ' + shlex.quote(REMOTE))
        output, errors = stdout.read().decode(), stderr.read().decode()
        code = stdout.channel.recv_exit_status()
    finally:
        client.close()
    sys.stdout.write(output)
    sys.stderr.write(errors)
    if code:
        raise SystemExit(code)
    if not args.test:
        print(f'Published {session or "(test)"} stage {args.stage} -> {settings["submission_root"]}/{team}/stage_{args.stage}. '
          'Tell the organizer the team label, stage and any MISSING items.')


if __name__ == '__main__':
    main()
