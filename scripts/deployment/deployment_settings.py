#!/usr/bin/env python3
"""Single reader for config/deployment.yaml, including the R1 address and ports.

Python callers use load()/r1(); shell callers use the CLI:
    python3 scripts/deployment/deployment_settings.py get r1.host
    python3 scripts/deployment/deployment_settings.py get r1_endpoint
EDGEAI_R1_HOST overrides r1.host; EDGEAI_R1_ENDPOINT overrides the derived router endpoint.
"""
import os
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
R1_KEYS = ('host', 'bridge_port', 'service_port', 'inference_port', 'desktop_port')


def load(root=ROOT):
    data = yaml.safe_load((Path(root)/'config/deployment.yaml').read_text(encoding='utf-8'))
    r1 = dict(data.get('r1') or {})
    missing = [key for key in R1_KEYS if key not in r1]
    if missing:
        raise ValueError('config/deployment.yaml r1 block lacks: '+', '.join(missing))
    r1['host'] = os.environ.get('EDGEAI_R1_HOST') or str(r1['host'])
    for key in R1_KEYS[1:]:
        r1[key] = int(r1[key])
    data['r1'] = r1
    data['r1_endpoint'] = (os.environ.get('EDGEAI_R1_ENDPOINT')
                           or f"tcp/{r1['host']}:{r1['bridge_port']}")
    return data


def r1(root=ROOT):
    return load(root)['r1']


def service_url(root=ROOT):
    settings = r1(root)
    return f"http://{settings['host']}:{settings['service_port']}"


def get(path, root=ROOT):
    value = load(root)
    for part in path.split('.'):
        value = value[part]
    return value


if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] != 'get':
        raise SystemExit('usage: deployment_settings.py get KEY[.SUBKEY]')
    print(get(sys.argv[2]))
