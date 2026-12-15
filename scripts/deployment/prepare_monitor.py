"""Prepare the shared R1 fleet monitor for simulated or physical robots."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def prepare(directory, *, task2b=True, physical=False, images=False, costmaps=False):
    directory = Path(directory).resolve()
    config = json.loads((directory/'mission-runtime.json').read_text())
    if physical and config.get('use_sim_time') is not False:
        raise ValueError('Physical monitoring requires use_sim_time=false')
    names = list(config['fleet']['robots'])
    token_file = Path(os.environ.get('EDGEAI_BRIDGE_TOKEN_FILE',str(ROOT/'runtime/r1-bridge.key')))
    if token_file.resolve() != (directory/'monitor.key').resolve():
        shutil.copyfile(token_file, directory/'monitor.key')
    (directory/'monitor.key').chmod(0o600)
    (directory/'monitor-address.json').write_text(json.dumps(dict(session=dict(
        session=directory.name, robots=names, use_sim_time=config.get('use_sim_time',True),
        images=images,costmaps=costmaps,
        task2b_interactive=task2b and config.get('task2b_interactive',False)))))
    subprocess.run([sys.executable, str(ROOT/'scripts/ros/prepare_session_rviz.py'),
        str(ROOT/'src/edgeai_exploration/rviz/exploration.rviz'), str(directory/'remote-monitor.rviz'),
        'false', os.environ.get('EDGEAI_CONTROLLER','rpp'), str(directory/'nav2-runtime.yaml')], check=True,
        env=dict(os.environ, EDGEAI_ROBOT_NAMES=','.join(names), EDGEAI_NAVIGATION_TEST='true'))
    import yaml
    path = directory/'remote-monitor.rviz'
    rviz = yaml.safe_load(path.read_text())
    def remove_truth(displays):
        return [dict(d, Displays=remove_truth(d['Displays'])) if 'Displays' in d else d
                for d in displays if '/truth/' not in d.get('Topic', {}).get('Value', '')]
    if not config.get('use_sim_time',True):
        rviz['Visualization Manager']['Displays'] = remove_truth(rviz['Visualization Manager']['Displays'])
    path.write_text(yaml.safe_dump(rviz, sort_keys=False))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory', type=Path, required=True)
    p.add_argument('--no-task2b', action='store_true')
    p.add_argument('--physical', action='store_true')
    p.add_argument('--images', action='store_true')
    p.add_argument('--costmaps', action='store_true')
    args = p.parse_args()
    prepare(args.directory,task2b=not args.no_task2b,physical=args.physical,
            images=args.images,costmaps=args.costmaps)


if __name__ == '__main__':
    main()
