"""Deploy a local bridge binary and manage each robot's communication processes."""
import argparse
import concurrent.futures
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'runtime/robot-tools/deps'))


def mission(path, session=None):
    if path.suffix.lower() in ('.yaml', '.yml'):
        from scripts.deployment.physical_config import prepare
        value = prepare(path, ROOT, session=session)
    else:
        value = json.loads(path.read_text(encoding='utf-8-sig'))
    if value.get('use_sim_time') is not False:
        raise ValueError('Physical robot mission must explicitly set use_sim_time=false')
    if not value.get('directory') or not value.get('project_root'):
        raise ValueError('Provide a prepared mission-runtime.json with directory and project_root')
    session = value['directory'].replace('\\', '/').rstrip('/').split('/')[-1]
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', session):
        raise ValueError('Invalid mission session directory name')
    placement = value.setdefault('deployment', {})
    placement['mode'] = 'distributed'
    if not placement.get('r1_endpoint'):
        raise ValueError('Mission deployment.r1_endpoint must specify the R1 bridge')
    fleet = value['fleet']
    for key in ('mapping_robots', 'search_robots', 'localization_robots'):
        if key not in fleet:
            raise ValueError('Prepared mission fleet is missing '+key)
    domains = placement.get('robot_domains', {})
    placement['robot_domains'] = {r: domains.get(r, int(placement.get('application_domain', 86))+2*i)
                                  for i, r in enumerate(fleet['robots'])}
    values = list(placement['robot_domains'].values())
    if any(type(v) is not int or not 0 <= v <= 232 for v in values) or len(set(values)) != len(values):
        raise ValueError('Robot application domains must be valid and distinct')
    return value, session


def default_binary():
    return ROOT/'runtime/robot-tools/zenoh-bridge-ros2dds'


READINESS_COMMAND = ('unset CONDA_OVERRIDE_CUDA; source "$HOME/team_code/TeamPlaceHolder/env.sh"; '
                     'export EDGEAI_ROS_ENV_ACTIVE=false ROS_DOMAIN_ID={domain}; '
                     'cd "$HOME/team_code/TeamPlaceHolder/project" && '
                     'exec timeout 60s bash scripts/ros/ros-command.sh python3 - {robot}')


def readiness(client, robot, domain):
    """Check, in the agent's own environment and domain, what the profiles consume."""
    import shlex
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError('Invalid application domain for '+robot)
    command = READINESS_COMMAND.format(domain=domain, robot=shlex.quote(robot))
    stdin, stdout, stderr = client.exec_command('bash -c '+shlex.quote(command), timeout=90)
    stdin.write(Path(__file__).with_name('app_readiness.py').read_text())
    stdin.channel.shutdown_write()
    output = stdout.read().decode(errors='replace')
    error = stderr.read().decode(errors='replace')
    stdout.channel.recv_exit_status()
    lines = [line for line in output.splitlines() if line.startswith('{')]
    if not lines:
        return dict(ok=False, error=(error or output)[-1500:])
    return json.loads(lines[-1])


def operate(robot, profile, password, request, binary, token):
    from robot_ssh import connect
    client = None
    try:
        client = connect(profile, password)
        # Never overwrite a binary/key used by an existing process.
        supervisor = Path(__file__).with_name('robot_services_remote.py').read_text()
        def remote(data):
            stdin, stdout, stderr = client.exec_command('python3 -', timeout=100)
            stdin.write('REQUEST = '+repr(data)+'\n'+supervisor)
            stdin.channel.shutdown_write()
            output = stdout.read().decode()
            error = stderr.read().decode()
            code = stdout.channel.recv_exit_status()
            result = json.loads(output) if output else dict(ok=False, error=error)
            if code:
                result.update(ok=False)
                if error:
                    result['stderr'] = error
            return result
        if request['action'] != 'start':
            return dict(robot=robot, **remote(dict(request, robot=robot)))
        status = remote(dict(action='status'))
        if not any(p.get('running') for p in status.get('processes', {}).values()):
            sftp = client.open_sftp()
            home = sftp.normalize('.')
            directory = home+'/team_code/TeamPlaceHolder/runtime/services'
            # Require source deployment first rather than creating a fake ready workspace.
            sftp.stat(home+'/team_code/TeamPlaceHolder/env.sh')
            for suffix in ('runtime', 'runtime/services'):
                try:
                    sftp.mkdir(home+'/team_code/TeamPlaceHolder/'+suffix)
                except OSError:
                    sftp.stat(home+'/team_code/TeamPlaceHolder/'+suffix)
            for source, name, mode in ((binary, 'bridge-binary', 0o755), (token, 'bridge.key', 0o600)):
                destination = directory+'/'+name
                sftp.put(str(source), destination+'.upload')
                sftp.chmod(destination+'.upload', mode)
                sftp.posix_rename(destination+'.upload', destination)
            sftp.close()
        result = dict(robot=robot, **remote(dict(request, robot=robot)))
        if result.get('ok'):
            # Services stay running on failure, so the operator can diagnose them.
            result['readiness'] = readiness(client, robot, request['config']['deployment']['robot_domains'][robot])
            if not result['readiness'].get('ok'):
                result.update(ok=False, error='Application-domain readiness failed: missing ' +
                              ', '.join(result['readiness'].get('missing') or ['probe output']))
        return result
    except Exception as error:
        return dict(robot=robot, ok=False, error=str(error))
    finally:
        if client:
            client.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=('start', 'stop', 'status'))
    p.add_argument('--config', type=Path, default=ROOT/'config/robot_hosts.json')
    p.add_argument('--robots', nargs='+', default=['all'])
    p.add_argument('--mission-config', type=Path)
    p.add_argument('--session')
    p.add_argument('--bridge-binary', type=Path, default=default_binary())
    p.add_argument('--token-file', type=Path, default=ROOT/'runtime/r1-bridge.key')
    p.add_argument('--enable-motion', action='store_true')
    p.add_argument('--replace', action='store_true',
                   help='Stop this team\'s services of another session/configuration before starting')
    args = p.parse_args()
    profiles = json.loads(args.config.read_text())
    selected = list(profiles) if args.robots == ['all'] else list(dict.fromkeys(args.robots))
    if not selected or set(selected)-set(profiles):
        p.error('Unknown robot selection')
    # Read credentials before session preparation starts any subprocess.
    credentials = json.loads(sys.stdin.read().lstrip('\ufeff'))
    request = dict(action=args.action)
    if args.action == 'start':
        try:
            if not args.mission_config:
                raise ValueError('Start requires --mission-config pointing to a prepared physical mission')
            config, session = mission(args.mission_config, args.session)
            if set(selected)-set(config['fleet']['robots']):
                raise ValueError('Selected robots must be registered in the mission fleet')
            for path in (args.bridge_binary, args.token_file):
                if not path.is_file():
                    raise ValueError('Local file missing: '+str(path))
            if args.bridge_binary.read_bytes()[:4] != b'\x7fELF':
                raise ValueError('Bridge binary must be the Linux executable')
            if not args.token_file.read_text().strip():
                raise ValueError('Empty bridge credential')
            digest = hashlib.sha256(json.dumps(config, sort_keys=True).encode()
                +args.bridge_binary.read_bytes()+args.token_file.read_bytes()).hexdigest()
            request.update(config=config, session=session, enable_motion=args.enable_motion, config_sha256=digest,
                           replace=args.replace)
        except (OSError, ValueError, KeyError) as error:
            p.error(str(error))
    directory = ROOT/'runtime/robot-services'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    directory.mkdir(parents=True)
    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(selected)) as pool:
        jobs = [pool.submit(operate, r, profiles[r], credentials[r], request, args.bridge_binary, args.token_file) for r in selected]
        for job in concurrent.futures.as_completed(jobs):
            result = job.result()
            results.append(result)
            print('['+result['robot']+'] '+json.dumps(result, ensure_ascii=False), flush=True)
            (directory/(result['robot']+'.json')).write_text(json.dumps(result, indent=2))
    for result in sorted(results, key=lambda r: r['robot']):
        detail = result.get('error') or result.get('operation', 'ok')
        if result.get('replaced_session'):
            detail += '; replaced session '+result['replaced_session']
        print(f"SUMMARY {result['robot']}: {'OK' if result['ok'] else 'FAIL'} - {detail}", flush=True)
    print('Results: '+str(directory))
    return 0 if all(r['ok'] for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
