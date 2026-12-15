"""Mark a freshly prepared physical session as resuming an earlier R1 session.

R1 copies the earlier session's finalized map, localization graph, handover
prior and target registry into the new session (coordinator_service.resume_session)
and the coordinator starts directly at the rescue stage. Nothing here starts
mapping or perception: navigation for every localized robot is launched by
localization, because no mapping profile is running in a resumed session.
"""
import argparse
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]


def mark(directory, previous, stage='rescue', fresh_localization=False):
    directory = Path(directory)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', previous) or previous == directory.name:
        raise ValueError('Invalid resume session: '+previous)
    path = directory/'mission-runtime.json'
    config = json.loads(path.read_text())
    config['resumed_from'] = previous
    if stage not in ('rescue', 'task2b'):
        raise ValueError('Resume stage must be rescue or task2b: '+stage)
    # fresh_localization: ignore the earlier handover pose entirely; R1 matches each
    # robot's scan against the saved map (robots may be anywhere, even carried).
    config['resume'] = dict(stage=stage, fresh_localization=bool(fresh_localization))
    config['fleet']['running_navigation_robots'] = []
    path.write_text(json.dumps(config, indent=2))
    sys.path.insert(0, str(ROOT/'scripts/remote'))
    from session_bootstrap import stage
    return stage(config, directory)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory', type=Path, required=True)
    p.add_argument('--resume-from', required=True)
    p.add_argument('--stage', choices=('rescue', 'task2b'), default='rescue')
    p.add_argument('--fresh-localization', action='store_true')
    args = p.parse_args()
    print(mark(args.directory, args.resume_from, args.stage, args.fresh_localization))
