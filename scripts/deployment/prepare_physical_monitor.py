"""Prepare the existing remote monitor for a physical session; start no nodes."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory', type=Path, required=True)
    p.add_argument('--no-task2b', action='store_true')
    args = p.parse_args()
    directory = args.directory.resolve()
    config = json.loads((directory/'mission-runtime.json').read_text())
    if config.get('use_sim_time') is not False:
        raise ValueError('Physical monitoring requires use_sim_time=false')
    names = list(config['fleet']['robots'])
    shutil.copyfile(ROOT/'runtime/r1-bridge.key', directory/'monitor.key')
    (directory/'monitor.key').chmod(0o600)
    (directory/'monitor-address.json').write_text(json.dumps(dict(session=dict(
        session=directory.name, robots=names, task2b_interactive=not args.no_task2b))))
    subprocess.run([sys.executable, str(ROOT/'scripts/ros/prepare_session_rviz.py'),
        str(ROOT/'src/edgeai_exploration/rviz/exploration.rviz'), str(directory/'remote-monitor.rviz'),
        'false', 'rpp', str(directory/'nav2-runtime.yaml')], check=True,
        env=dict(os.environ, EDGEAI_ROBOT_NAMES=','.join(names), EDGEAI_NAVIGATION_TEST='true'))
    import yaml
    path = directory/'remote-monitor.rviz'
    rviz = yaml.safe_load(path.read_text())
    def remove_truth(displays):
        return [dict(d, Displays=remove_truth(d['Displays'])) if 'Displays' in d else d
                for d in displays if '/truth/' not in d.get('Topic', {}).get('Value', '')]
    rviz['Visualization Manager']['Displays'] = remove_truth(rviz['Visualization Manager']['Displays'])
    path.write_text(yaml.safe_dump(rviz, sort_keys=False))


if __name__ == '__main__':
    main()
