#!/usr/bin/env python3
"""Fast pre-deployment checks for physical missions; never contacts robots or R1.

Catches the source mistakes that otherwise surface only on the robots:
syntax errors, undefined names, CRLF shell scripts, unparsable YAML, a physical
scene whose generated mission resources do not validate, and regressions in the
quick hardware/deployment unit tests.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import py_compile
import shutil
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
SOURCES = ('src', 'scripts')
EXCLUDED = ('src/vendor/', 'build/', 'install/', 'log/')
# Names injected at runtime by the caller (prepended source).
ALLOWED_UNDEFINED = {('scripts/deployment/robot_services_remote.py', 'REQUEST')}
QUICK_TESTS = ('tests.deployment.test_wheel_velocity', 'tests.deployment.test_robot_deployment',
               'tests.deployment.test_robot_hardware', 'tests.deployment.test_hardware_service',
               'tests.exploration.test_motion_limits', 'tests.exploration.test_mapping_resume')
# Fixed scratch session; removed after the check.
SCRATCH = 'preflight-check'
# Last passing input digest. An identical source tree and scene skip the checks.
PASS_RECORD = 'runtime/preflight-pass.json'
DIGEST_ROOTS = ('src', 'scripts', 'config', 'tests')
DIGEST_EXCLUDED = (*EXCLUDED, 'tests/results/')


def files(pattern):
    for base in SOURCES:
        for path in sorted((ROOT/base).rglob(pattern)):
            relative = path.relative_to(ROOT).as_posix()
            if '__pycache__' not in relative and not relative.startswith(EXCLUDED):
                yield path, relative


def check_python(problems):
    for path, relative in files('*.py'):
        try:
            py_compile.compile(str(path), doraise=True, cfile=str(ROOT/'runtime/.preflight.pyc'))
        except py_compile.PyCompileError as error:
            problems.append(f'syntax: {relative}: {error.msg.strip()}')
    (ROOT/'runtime/.preflight.pyc').unlink(missing_ok=True)
    targets = [str(ROOT/base) for base in SOURCES]
    result = subprocess.run([sys.executable, '-m', 'pyflakes', *targets], capture_output=True, text=True)
    if result.returncode not in (0, 1) and not result.stdout:
        problems.append('pyflakes unavailable: '+result.stderr.strip()[-300:])
        return
    for line in result.stdout.splitlines():
        if 'undefined name' not in line and 'referenced before assignment' not in line:
            continue
        relative = Path(line.split(':', 1)[0]).resolve().relative_to(ROOT).as_posix()
        if relative.startswith(EXCLUDED):
            continue
        name = line.rsplit("'", 2)[-2] if line.count("'") >= 2 else ''
        if (relative, name) not in ALLOWED_UNDEFINED:
            problems.append('undefined: '+line.replace(str(ROOT)+'/', ''))


def check_text(problems):
    import yaml
    for path, relative in files('*.sh'):
        if b'\r\n' in path.read_bytes():
            problems.append(f'CRLF shell script (breaks bash on robots): {relative}')
    configs = [*sorted((ROOT/'config').rglob('*.yaml')), *sorted((ROOT/'src').glob('*/config/*.yaml'))]
    for path in configs:
        try:
            yaml.safe_load(path.read_text(encoding='utf-8-sig'))
        except yaml.YAMLError as error:
            problems.append(f'yaml: {path.relative_to(ROOT).as_posix()}: {error}')


def check_scene(scene, problems):
    """Generate the mission resources exactly as a start does, then validate them."""
    import yaml
    sys.path[:0] = [str(ROOT/'scripts/deployment'), str(ROOT/'src/edgeai_mission')]
    from physical_config import prepare
    output = ROOT/'runtime/sessions/physical'/SCRATCH
    try:
        prepare(scene, ROOT, SCRATCH)
        from edgeai_tasks.rescue_policy import validate_config
        validate_config(yaml.safe_load((output/'rescue-config.yaml').read_text()))
        for name in ('cooperative-rescue-config.yaml', 'nav2-runtime.yaml', 'target-search-config.yaml',
                     'fleet-localization-config.yaml'):
            yaml.safe_load((output/name).read_text())
        json.loads((output/'motion-limits.json').read_text())  # Warnings were printed by preparation.
    except Exception as error:  # Report every kind of preparation failure.
        problems.append(f'scene: {type(error).__name__}: {error}')
    finally:
        if output.parent == ROOT/'runtime/sessions/physical' and output.name == SCRATCH:
            shutil.rmtree(output, ignore_errors=True)


def check_tests(problems):
    stream = io.StringIO()
    suite = unittest.defaultTestLoader.loadTestsFromNames(QUICK_TESTS)
    result = unittest.TextTestRunner(stream=stream, verbosity=0).run(suite)
    for test, trace in result.failures + result.errors:
        problems.append(f'test: {test.id()}: {trace.strip().splitlines()[-1]}')


def input_digest(scene):
    """Content hash of everything the checks read: sources, configs, tests and the scene."""
    import os
    digest = hashlib.sha256()
    for base in DIGEST_ROOTS:
        # Prune excluded trees while walking: tests/results alone holds thousands of files.
        for directory, subdirectories, names in os.walk(ROOT/base):
            relative_dir = Path(directory).relative_to(ROOT).as_posix()+'/'
            subdirectories[:] = sorted(d for d in subdirectories if d != '__pycache__'
                                       and not (relative_dir+d+'/').startswith(DIGEST_EXCLUDED))
            for name in sorted(names):
                if name.endswith('.pyc'):
                    continue
                relative = relative_dir+name
                digest.update(relative.encode()+b'\0'+(ROOT/relative).read_bytes()+b'\0')
    scene = Path(scene).resolve()
    digest.update(b'scene\0'+str(scene).encode()+b'\0'+scene.read_bytes())
    digest.update(sys.version.encode())
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--force', action='store_true', help='run even if this exact input already passed')
    args = parser.parse_args()
    sys.path.insert(0, str(ROOT))
    record = ROOT/PASS_RECORD
    digest = input_digest(args.scene)
    if not args.force and record.is_file():
        try:
            previous = json.loads(record.read_text())
        except ValueError:
            previous = {}
        if previous.get('digest') == digest:
            print(f'preflight: sources and scene unchanged since the pass at {previous.get("passed_at")}; '
                  'skipped (--force to rerun)', flush=True)
            return 0
    problems = []
    for name, check in (('python', lambda: check_python(problems)), ('text', lambda: check_text(problems)),
                        ('scene', lambda: check_scene(args.scene, problems)),
                        ('tests', lambda: check_tests(problems))):
        before = len(problems)
        check()
        print(f'preflight {name}: ' + ('ok' if len(problems) == before else f'{len(problems)-before} problem(s)'),
              flush=True)
    for problem in problems:
        print('  - '+problem)
    if problems:
        record.unlink(missing_ok=True)
        return 1
    import datetime
    record.write_text(json.dumps(dict(digest=digest, scene=str(args.scene),
        passed_at=datetime.datetime.now().astimezone().isoformat(timespec='seconds'))))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
