#!/usr/bin/env python3
"""Bind only the student-owned project environment to this robot's application domain."""
import getpass
import json
from pathlib import Path
import re

import yaml


def main():
    root = Path(__file__).resolve().parents[2]
    hosts = json.loads((root / 'config/robot_hosts.json').read_text())
    matches = [(robot, host) for robot, host in hosts.items() if host['username'] == getpass.getuser()]
    if len(matches) != 1:
        raise RuntimeError('Cannot uniquely identify this robot account')
    robot, host = matches[0]
    interfaces = yaml.safe_load((root / 'src/edgeai_hardware/config/hardware_interfaces.yaml').read_text())
    profile = interfaces['robots'][host['name']]
    if profile['namespace'] != robot or profile['domain_id'] != host['domain']:
        raise RuntimeError('Host inventory and hardware interface configuration disagree')
    domain = profile.get('application_domain', interfaces['application_domain'])
    if type(domain) is not int or not 0 <= domain <= 232 or domain in {p['domain'] for p in hosts.values()}:
        raise RuntimeError('Application domain must be valid and separate from hardware domains')
    manifest = root.parent / 'environment/pixi.toml'
    text, count = re.subn(r'(?m)^ROS_DOMAIN_ID\s*=\s*"[0-9]+"\s*$',
                          f'ROS_DOMAIN_ID = "{domain}"', manifest.read_text())
    if count != 1:
        raise RuntimeError('Expected exactly one ROS_DOMAIN_ID in the project Pixi activation')
    if text != manifest.read_text():
        manifest.write_text(text)
    (root.parent / 'robot-identity.json').write_text(json.dumps({
        'robot': robot, 'name': host['name'], 'hardware_domain': host['domain'],
        'application_domain': domain}, indent=2))
    print(domain)


if __name__ == '__main__':
    main()
