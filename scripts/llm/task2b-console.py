#!/usr/bin/env python3
"""Stream R1 responses and submit one validated plan at a time."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/edgeai_mission/scripts'))
from prepare_mission import load_task2b_plan

# Leave room for the instruction, schema and the existing 8192-token output budget.
HISTORY_BYTES = 6000
FLEET_CONTEXT_BYTES = 8000
CONTEXT_FILE_BYTES = 128 * 1024


def context_json(context):
    """Bound even caller-supplied context without emitting broken JSON."""
    if context is None:
        context = dict(status='missing', reason='No session fleet context supplied')
    encoded = json.dumps(context, ensure_ascii=True, separators=(',', ':'), allow_nan=False)
    if len(encoded.encode('utf-8')) <= FLEET_CONTEXT_BYTES:
        return encoded
    # Keep complete robot records in roster order; never silently hide truncation.
    if isinstance(context, dict) and isinstance(context.get('robots'), dict):
        context = dict(context, robots=dict(context['robots']), truncated=True)
        omitted = 0
        while context['robots']:
            context['robots'].popitem()
            omitted += 1
            context['omitted_robot_count'] = omitted
            encoded = json.dumps(context, ensure_ascii=True, separators=(',', ':'), allow_nan=False)
            if len(encoded.encode('utf-8')) <= FLEET_CONTEXT_BYTES:
                return encoded
    return json.dumps(dict(status='omitted', reason='Fleet context exceeds byte budget', truncated=True))


def allocation_context(context):
    """Expose only startup status, positions, tasks and prior results to the planner."""
    if not isinstance(context, dict):
        return {'robots': {}}
    result = {'robots': {}}
    for name, row in context.get('robots', {}).items():
        if not isinstance(row, dict):
            continue
        pose = row.get('pose', {})
        position = ({'frame': 'map', **{key: pose[key] for key in ('x', 'y', 'yaw')}}
                    if isinstance(pose, dict) and pose.get('status') == 'available'
                    and all(key in pose for key in ('x', 'y', 'yaw')) else None)
        assignment = row.get('assignment', {})
        task = {key: assignment[key] for key in ('target_id', 'state') if key in assignment}
        navigation = row.get('runtime', {}).get('navigation')
        if navigation:
            task['state'] = navigation
        result['robots'][name] = {'enabled': row.get('enabled'),
                                 'position': position, 'current_task': task or None}
    active = context.get('active_plan')
    if isinstance(active, dict):
        result['current_tasks'] = {key: active[key] for key in ('tasks', 'states') if key in active}
    outcomes = context.get('recent_task_outcomes')
    if isinstance(outcomes, list):
        result['previous_results'] = [{key: row[key] for key in
            ('target_id', 'id', 'task', 'state', 'status', 'success', 'reason') if key in row}
            for row in outcomes if isinstance(row, dict)]
    return result


def fleet_context(run, settings, *, now=None):
    """Read bounded session-local evidence only; no ROS, subprocesses or network.

    enabled-robots is an activation ledger, NOT a complete enabled membership list.
    rescue-fleet-status supplies observed enabled/assignment state when fresh.
    events.jsonl supplies last reported assignments; submission-robots supplies
    estimated map poses, never physical truth or a navigation health guarantee.
    """
    run = Path(run).resolve()
    now = time.time() if now is None else now
    sources = {}

    def read(name, *, tail=False):
        path = run / name
        meta = sources[name] = dict(status='missing')
        try:
            if path.resolve().parent != run:
                meta['status'] = 'outside_session'
                return None
            with path.open('rb') as stream:
                info = os.fstat(stream.fileno())
                meta.update(file_mtime_unix_s=info.st_mtime,
                            local_file_age_s=round(now-info.st_mtime, 3))
                if tail and info.st_size > CONTEXT_FILE_BYTES:
                    stream.seek(-CONTEXT_FILE_BYTES, os.SEEK_END)
                    stream.readline()  # Skip a partial leading record.
                raw = stream.read(CONTEXT_FILE_BYTES+1)
            if len(raw) > CONTEXT_FILE_BYTES:
                meta['status'] = 'too_large'
                return None
            meta['status'] = 'read'
            return raw.decode('utf-8')
        except FileNotFoundError:
            return None
        except (OSError, UnicodeError):
            meta['status'] = 'unreadable'
            return None

    def load(name):
        raw = read(name)
        if raw is not None:
            try:
                def invalid_constant(value):
                    raise ValueError(value)
                def finite_float(value):
                    parsed = float(value)
                    if not math.isfinite(parsed):
                        raise ValueError(value)
                    return parsed
                value = json.loads(raw, parse_constant=invalid_constant, parse_float=finite_float)
                if value is None:
                    raise ValueError('Null snapshot')
                return value
            except (ValueError, RecursionError):
                sources[name]['status'] = 'invalid'
        return None

    live_name = 'rescue-fleet-status.json'
    live = load(live_name)
    if live is not None:
        try:
            if (not isinstance(live, dict) or not isinstance(live.get('robots'), dict)
                    or type(live.get('stamp_ns')) is not int or live['stamp_ns'] < 0
                    or type(live.get('observed_wall_unix_s')) not in (int, float)
                    or not math.isfinite(live['observed_wall_unix_s'])):
                raise ValueError('Invalid live fleet envelope')
            if live.get('session_id') != run.name:
                sources[live_name]['status'] = 'session_mismatch'
                live = None
            else:
                age = now-live['observed_wall_unix_s']
                sources[live_name].update(observed_wall_unix_s=live['observed_wall_unix_s'],
                    stamp_ns=live['stamp_ns'], report_age_s=round(age, 3),
                    status='recent_report' if 0 <= age <= 5 else 'stale_report')
        except (ValueError, TypeError, OverflowError):
            sources[live_name]['status'] = 'invalid'
            live = None

    enabled = load('enabled-robots.json')
    if enabled is not None and (not isinstance(enabled, list) or
                                any(not isinstance(r, str) for r in enabled)):
        sources['enabled-robots.json']['status'] = 'invalid'
        enabled = None
    snapshot = load('submission-robots.json')
    if snapshot is not None and (not isinstance(snapshot, dict) or
                                not isinstance(snapshot.get('robots'), dict)):
        sources['submission-robots.json']['status'] = 'invalid'
        snapshot = None

    assignment = None
    raw = read('events.jsonl', tail=True)
    for line in (raw or '').splitlines()[-128:]:
        try:
            event = json.loads(line)
            if event.get('source') != 'fleet' or not isinstance(event.get('data'), dict):
                continue
            stamp = datetime.fromisoformat(event['time'])
            if stamp.tzinfo is None:
                continue
            age = now-stamp.timestamp()
            if not math.isfinite(age):
                continue
            if assignment is None or stamp.timestamp() >= assignment[0]:
                assignment = (stamp.timestamp(), event['data'])
        except (ValueError, KeyError, TypeError, AttributeError, RecursionError):
            continue
    if assignment:
        sources['events.jsonl'].update(reported_unix_s=assignment[0],
            report_age_s=round(now-assignment[0], 3),
            status='recent_report' if 0 <= now-assignment[0] <= 45 else 'stale_report')
    elif raw is not None:
        sources['events.jsonl']['status'] = 'no_fleet_report_in_tail'

    fleet = settings['fleet']
    rows = {}
    for robot in fleet['localization_robots']:
        row = dict(registered=True, enabled=None,
                   activation_recorded=True if enabled is not None and robot in enabled else None,
                   configured_for_rescue=robot in fleet.get('task_robots', {}).get('single_rescue', []),
                   busy=None, health='unknown')
        if row['activation_recorded']:
            row['activation_source'] = 'enabled-robots.json (activation record only)'
        state = assignment[1].get(robot) if assignment else None
        if isinstance(state, str):
            row['assignment'] = dict(state=state[:120], source='events.jsonl')
            if sources['events.jsonl']['status'] == 'recent_report':
                if state in ('SENDING', 'ACTIVE', 'CANCELING', 'CHECKING'):
                    row['busy'] = True
                elif state == 'READY':
                    row['busy'] = False
        else:
            row['assignment'] = dict(status='missing')
        row['runtime'] = dict(status='missing', source=live_name)
        if live is not None:
            observed = live['robots'].get(robot)
            status = sources[live_name]['status']
            if not isinstance(observed, dict):
                status = 'missing'
            elif (observed.get('registered') is not True
                    or any(type(observed.get(key)) is not bool
                           for key in ('enabled', 'authority_fresh', 'idle'))
                    or 'goal' not in observed
                    or (observed['goal'] is not None and not isinstance(observed['goal'], dict))):
                status = 'invalid'
            # A live snapshot supersedes old log summaries, including missing rows.
            row['busy'] = None
            row['runtime']['status'] = status
            row['assignment'] = dict(status=status, source=live_name)
            if status == 'recent_report':
                row['enabled'] = observed['enabled']
                row['enabled_source'] = live_name
                row['runtime'].update({key: observed[key] for key in ('authority_fresh', 'idle')})
                row['runtime'].update({key: observed[key][:80] if isinstance(observed.get(key), str) else None
                                       for key in ('phase', 'mode', 'activity', 'navigation')})
                goal = observed['goal']
                row['assignment']['goal_present'] = goal is not None
                if goal is not None and type(goal.get('target_id')) is int:
                    row['assignment']['target_id'] = goal['target_id']
                if goal is not None or observed.get('navigation') in ('SENDING', 'ACTIVE', 'CANCELING', 'CHECKING'):
                    row['busy'] = True
                elif observed['enabled'] and observed['authority_fresh'] and observed['idle']:
                    row['busy'] = False
        pose = snapshot['robots'].get(robot) if snapshot else None
        if isinstance(pose, dict):
            row['pose'] = dict(status=str(pose.get('pose_status', 'missing'))[:40],
                               source='submission-robots.json')
            # Local mirror mtime is receipt evidence only, not a sensor timestamp.
            if not 0 <= sources['submission-robots.json']['local_file_age_s'] <= 5:
                row['pose']['status'] = 'stale_file'
            elif pose.get('pose_status') == 'available':
                try:
                    values = {key: pose.get(key) for key in ('x', 'y', 'yaw')}
                    if not all(type(value) in (int, float) and math.isfinite(value)
                               for value in values.values()):
                        raise ValueError('Invalid pose coordinates')
                    row['pose'].update({key: round(value, 3) for key, value in values.items()})
                except (ValueError, OverflowError):
                    row['pose']['status'] = 'invalid'
            if type(snapshot.get('ros_s')) in (int, float):
                row['pose']['ros_s'] = snapshot['ros_s']
        else:
            row['pose'] = dict(status='missing')
        rows[robot] = row
    context = dict(session_id=run.name, collected_unix_s=now, registered_count=len(rows),
                   roster_source='settings.fleet.localization_robots',
                   sources=sources, robots=rows)
    active_plan=load('task2b-active-plan.json')
    if isinstance(active_plan,dict):
        context['active_plan']={k:active_plan[k] for k in ('round','tasks','states') if k in active_plan}
    # Keep historical outcomes separate from current states. A past failure is
    # not evidence that the robot is still unavailable after a retry/reassignment.
    outcomes = {}
    def retain_outcome(row, source):
        if not isinstance(row, dict):
            return
        summary = {'source': source}
        for key in ('phase','round','id','target_id','task','state','status','success','reason','sim_time'):
            value = row.get(key)
            if key not in row:
                continue
            if isinstance(value, str):
                summary[key] = value[:240]
            elif value is None or type(value) in (int,bool) or (type(value) is float and math.isfinite(value)):
                summary[key] = value
        identity = (summary.get('round'),summary.get('id',summary.get('target_id',summary.get('task'))))
        outcomes.pop(identity,None)
        outcomes[identity] = summary
    checkpoint = load('coordinator-checkpoint.json')
    if isinstance(checkpoint,dict):
        if checkpoint.get('session') == run.name:
            context['session'] = {key:checkpoint[key] for key in ('stage','localization_ready') if key in checkpoint}
            if isinstance(checkpoint.get('missing_targets'),list):
                context['session']['missing_targets'] = checkpoint['missing_targets'][:16]
            records = checkpoint.get('task2b_results',[])
            if isinstance(records,list):
                for row in records[-6:]:
                    retain_outcome(row,'coordinator-checkpoint.json')
        else:
            sources['coordinator-checkpoint.json']['status'] = 'session_mismatch'
    raw = read('mission-events.jsonl',tail=True)
    for line in (raw or '').splitlines():
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if not isinstance(event,dict):
            continue
        if event.get('phase') in ('TASK2B_TASK','TASK2B_RETRY','TASK_FINISHED','STAGE_REJECTED'):
            if event.get('phase') == 'TASK2B_TASK' and event.get('state') == 'running':
                continue
            retain_outcome(event,'mission-events.jsonl')
    if outcomes:
        context['recent_task_outcomes'] = list(outcomes.values())[-6:]
    return json.loads(context_json(context))


def round_directories(run):
    return sorted(run.glob('task2b-round-*'), key=lambda p: int(p.name.rsplit('-', 1)[1]))


def previous_turns(run):
    """Reconstruct the conversation from the run's existing audit files."""
    for folder in round_directories(run):
        audit = folder / 'inference.jsonl'
        if not audit.is_file():
            continue
        turns = []
        for line in audit.read_text(encoding='utf-8').splitlines():
            try:
                entry = json.loads(line)
                instruction = entry['instruction']
                if not instruction or not isinstance(instruction, str):
                    continue
                reply = ('I did not produce a valid rescue plan.' if entry.get('error')
                         else json.dumps(json.loads(entry['content']), separators=(',', ':')))
            except (ValueError, KeyError, TypeError):
                continue
            status = 'plan generation failed' if entry.get('error') else 'plan not dispatched'
            outcome = {'status': status}
            if entry.get('error'):
                outcome['error'] = str(entry['error'])[:512]
            request_id = entry.get('request_id','')
            if (isinstance(request_id,str) and len(request_id)==32
                    and all(c in '0123456789abcdef' for c in request_id)):
                try:
                    saved_path=folder/('task2b-request-'+request_id+'.json')
                    if saved_path.stat().st_size<=CONTEXT_FILE_BYTES:
                        saved=json.loads(saved_path.read_text(encoding='utf-8'))
                        if saved.get('instruction')==instruction:
                            outcome['request_status']=saved.get('status')
                            if saved.get('status') in ('confirmed','cancelled'):
                                outcome['status']=saved['status']
                            if isinstance(saved.get('error'),str) and saved['error']:
                                outcome['error']=saved['error'][:512]
                except (OSError,ValueError,TypeError,AttributeError):
                    pass
            turns.append((instruction, reply, outcome))

        submitted = folder / 'task2b-instruction.txt'
        if turns and (folder / 'task2b-submitted.json').is_file() and submitted.is_file():
            accepted = submitted.read_text(encoding='utf-8').strip()
            for instruction, _, outcome in reversed(turns):
                if instruction == accepted and outcome['status'] in ('plan not dispatched','confirmed'):
                    outcome['status'] = 'dispatched'
                    result = folder / 'result.json'
                    if result.is_file():
                        try:
                            saved = json.loads(result.read_text(encoding='utf-8'))
                            outcome.update({key:saved[key] for key in ('states','success','reason','paused','round') if key in saved})
                        except (ValueError, KeyError, TypeError):
                            pass
                    break
        yield from turns


def history_messages(turns, instruction):
    """Keep recent complete turns and pass coordinator results as separate facts."""
    selected = []
    remaining = HISTORY_BYTES
    for turn in reversed(list(turns)):
        try:
            size = len(json.dumps(turn, ensure_ascii=False).encode('utf-8')) + 80
        except UnicodeEncodeError:
            continue
        if size > remaining:
            break
        selected.append(turn)
        remaining -= size

    messages = []
    outcomes = []
    for previous, reply, outcome in reversed(selected):
        messages.extend([{'role': 'user', 'content': previous},
                         {'role': 'assistant', 'content': reply}])
        outcomes.append(outcome)
    if outcomes:
        instruction = (
            'Execution status for the prior turns, oldest first: '
            + json.dumps(outcomes, separators=(',', ':'))
            + '\nLatest operator instruction: ' + instruction
        )
    messages.append({'role': 'user', 'content': instruction})
    return messages


def setup_line_editing(rounds):
    if not sys.stdin.isatty():
        return None
    try:
        import readline
    except ImportError:
        return None
    readline.set_auto_history(False)
    readline.parse_and_bind(r'"\e[A": previous-history')
    readline.parse_and_bind(r'"\e[B": next-history')
    readline.parse_and_bind(r'"\C-h": backward-delete-char')
    readline.parse_and_bind(r'"\C-?": backward-delete-char')
    for folder in rounds:
        saved = folder / 'task2b-instruction.txt'
        if saved.is_file():
            instruction = saved.read_text(encoding='utf-8').strip()
            if instruction:
                readline.add_history(instruction)
    return readline


def read_stream(response, display, record=None, on_chunk=None):
    labels = {'reasoning_content': 'R1 reasoning / R1 思考', 'content': 'R1 generated plan / R1 生成内容'}
    shown, finished = None, None
    chunks = {key: [] for key in labels}
    if record is not None:
        record.update(chunks)
    for line in response:
        if not line.startswith(b'data:'):
            continue
        payload = line[5:].strip()
        if payload == b'[DONE]':
            break
        event = json.loads(payload)
        if record is not None and event.get('model'):
            record['model'] = event['model']
        if 'error' in event:
            raise ValueError(event['error'].get('message', 'R1 stream failed'))
        for choice in event.get('choices', []):
            for key, label in labels.items():
                if chunk := choice.get('delta', {}).get(key):
                    chunks[key].append(chunk)
                    if on_chunk is not None:
                        on_chunk(key, chunk)
                    if display:
                        if shown != key:
                            print(f'\n{label}')
                            shown = key
                        # Keep remote terminal control sequences inert.
                        safe = ''.join(c if c.isprintable() or c in '\n\t' else repr(c)[1:-1] for c in chunk)
                        print(safe, end='', flush=True)
            if choice.get('finish_reason'):
                finished = choice['finish_reason']
    if display and shown:
        print(flush=True)
    if record is not None:
        record['finish_reason'] = finished
    if finished != 'stop' or not chunks['content']:
        raise ValueError(f'R1 did not return a complete plan (finish_reason: {finished})')
    return json.loads(''.join(chunks['content']))


def constrain_navigation_schema(request, targets, context=None):
    """Separate rescue, coordinate navigation and references to known destinations."""
    tasks = request['response_format']['schema']['properties']['tasks']
    branches = tasks['items']['oneOf']
    known = {row['id'] for row in targets}
    if isinstance(context, dict):
        for row in (context.get('active_plan') or {}).get('tasks', []):
            if isinstance(row, dict) and type(row.get('target_id')) is int:
                known.add(row['target_id'])
    if known:
        branches[2]['properties']['target_id'] = {'type': 'integer', 'enum': sorted(known)}
    else:
        branches.pop()


def resolve_plan(url, instruction, targets, names, *, turns=(), display=False, record=None, robot_names=(), on_chunk=None,
                 context=None):
    try:
        instruction.encode('utf-8', errors='strict')
    except UnicodeEncodeError as error:
        raise ValueError('Invalid terminal input encoding / 终端输入编码无效，请重新粘贴整行') from error
    request = json.loads(Path(__file__).with_name('task2b-example-request.json').read_text(encoding='utf-8'))
    constrain_navigation_schema(request, targets, context)
    lookup = ', '.join(
        f"{names.get(str(t['id']), str(t['id']))} = {t['id']} ({t['type']})" for t in targets
    )
    request['messages'][0]['content'] = Path(__file__).with_name('task2b-prompt.txt').read_text(encoding='utf-8').replace(
        '{{TARGETS}}',lookup).replace('{{ROBOTS}}',', '.join(robot_names))
    request['messages'][0]['content'] += '\nRobot status and task results:\n' + context_json(allocation_context(context))
    request['messages'][1:] = history_messages(turns, instruction)
    request['stream'] = True
    if record is not None:
        record['request'] = request
    headers = {'Content-Type': 'application/json', 'Accept': 'text/event-stream'}
    key_file = ROOT / 'runtime/r1-api.key'
    if not key_file.is_file():
        key_file = Path.home() / 'edgeai-inference/api.key'
    key = os.environ.get('EDGEAI_R1_API_KEY') or (key_file.read_text().strip() if key_file.is_file() else '')
    if key:
        headers['Authorization'] = 'Bearer ' + key
    req = urllib.request.Request(url.rstrip('/') + '/v1/chat/completions',
                                 data=json.dumps(request, ensure_ascii=False).encode('utf-8'), headers=headers)
    direct = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with direct.open(req, timeout=480) as response:
            return read_stream(response, display, record, on_chunk)
    except urllib.error.HTTPError as error:
        with error:
            try:
                detail = json.loads(error.read(4096))['error']['message']
            except (ValueError, KeyError, TypeError):
                detail = error.reason
        raise ValueError(f'R1 HTTP {error.code}: {detail}') from error


def activation_robots(plan, settings, run):
    """Wake explicit standby assignments; preserve already running default cars."""
    active=set(settings['fleet']['task_robots']['single_rescue'])
    try:
        status=json.loads((Path(run)/'rescue-fleet-status.json').read_text())
        if status.get('session_id') == Path(run).name:
            active={r for r,row in status['robots'].items() if row.get('enabled') is True}
    except (OSError,ValueError,KeyError,TypeError):
        pass
    return list(dict.fromkeys(plan.get('enable_robots', [])+
        [r for task in plan.get('tasks',[]) for r in task.get('robots',[])+task.get('required_robots',[]) if r not in active]))


def validate_plan(candidate, settings, targets):
    """Run the same structural and map/resource checks on the inference host."""
    sys.path.insert(0, str(ROOT / 'src/edgeai_mission'))
    from edgeai_tasks.instruction_plan import prepare_instruction
    from edgeai_tasks.instruction_updates import merge_instruction
    run=Path(settings['directory'])
    raw=json.loads(Path(candidate).read_text())
    # Validate the delta before expanding it, so invalid fields are never hidden.
    previous_path=run/'task2b-active-plan.json'
    saved=json.loads(previous_path.read_text()) if previous_path.exists() else {}
    previous=saved.get('tasks',[])
    load_task2b_plan(candidate, targets, settings['fleet']['localization_robots'],
                     dependency_targets=[t['target_id'] for t in previous],
                     existing_targets=[dict(id=t['target_id'],type=t['kind']) for t in previous])
    if (not raw['tasks'] and not raw.get('cancel_targets') and not raw.get('cancel_robots')
            and raw.get('mode','merge')=='merge' and raw.get('action')!='replace_all'):
        Path(candidate).with_name('task2b-update.json').write_text(json.dumps(dict(no_op=True)))
        return []
    participants={}
    status_path=run/'rescue-fleet-status.json'
    if status_path.exists():
        status=json.loads(status_path.read_text())
        age=time.time()-status.get('observed_wall_unix_s',0)
        if status.get('session_id')==run.name and 0<=age<=5.:
            for robot,row in status.get('robots',{}).items():
                if row.get('goal') and row.get('enabled'):
                    participants.setdefault(row['goal']['target_id'],[]).append(robot)
    completed={t['target_id'] for t in previous if saved.get('states',{}).get(t['id'])=='succeeded'}
    effective,update=merge_instruction(raw,previous,participants,{r['id']:r['type'] for r in targets},
        completed=completed,robot_names=settings['fleet']['localization_robots'])
    effective_path=Path(candidate).with_name('task2b-effective-plan.json')
    effective_path.write_text(json.dumps(effective))
    tasks=load_task2b_plan(effective_path,targets,settings['fleet']['localization_robots'])
    prepare_instruction(settings, tasks)
    update_path=Path(candidate).with_name('task2b-update.json')
    update_path.write_text(json.dumps(update))
    return tasks


def submit_round(directory, run, url, settings, targets, *, history=None):
    submitted = directory / 'task2b-submitted.json'
    while not (run / 'mission-result.json').exists():
        try:
            instruction = input('Task 2B instruction / 救援指令 (:quit to finish, Enter to close): ').strip()
        except UnicodeDecodeError:
            print('Invalid terminal input encoding / 终端输入编码无效，请重新粘贴整行', file=sys.stderr)
            continue
        if not instruction:
            return False
        if instruction == ':quit':
            (directory / 'finish').touch()
            return False
        if history is not None and not any(0xD800 <= ord(c) <= 0xDFFF for c in instruction):
            if history.get_history_item(history.get_current_history_length()) != instruction:
                history.add_history(instruction)
        candidate = directory / 'task2b-plan-candidate.json'
        record = dict(instruction=instruction, timestamp_unix_s=time.time())
        started = time.monotonic()
        try:
            print('Waiting for R1 / 正在生成任务计划…', flush=True)
            plan = resolve_plan(url, instruction, targets, settings.get('task2b_target_names', {}),
                                turns=previous_turns(run), display=True, record=record,
                                robot_names=settings['fleet']['localization_robots'],
                                context=fleet_context(run, settings))
            candidate.write_text(json.dumps(plan, indent=2), encoding='utf-8')
            tasks = validate_plan(candidate, settings, targets)
        except (OSError, ValueError, KeyError, IndexError, TypeError) as error:
            record['error'] = str(error)
            print(f'Plan rejected / 计划未提交: {error}', file=sys.stderr)
            continue
        finally:
            for key in ('reasoning_content', 'content'):
                record[key] = ''.join(record.get(key, []))
            record['elapsed_s'] = time.monotonic()-started
            with (directory / 'inference.jsonl').open('a', encoding='utf-8') as output:
                output.write(json.dumps(record, ensure_ascii=True)+'\n')
        print('Plan validated / 计划结构校验通过。')
        if input('Execute this plan? / 执行此计划？ [y/N] ').strip().lower() != 'y':
            continue
        if (run / 'mission-result.json').exists() or submitted.exists():
            raise ValueError('The mission has already ended')
        requested=activation_robots(plan,settings,run)
        disabled=plan.get('disable_robots', [])
        if requested or disabled:
            sys.path.insert(0,str(ROOT/'scripts/remote'))
            from robot_control import activate
            if disabled:activate(disabled,run.name,enabled=False)
            if requested:activate(requested,run.name)
            enabled_path=run/'enabled-robots.json'
            enabled=json.loads(enabled_path.read_text()) if enabled_path.exists() else []
            temporary=enabled_path.with_suffix('.tmp')
            temporary.write_text(json.dumps([r for r in dict.fromkeys(enabled+requested) if r not in disabled]))
            temporary.replace(enabled_path)
        if json.loads((directory/'task2b-update.json').read_text()).get('no_op'):
            print('No task changes / 没有任务变更；保留当前执行状态。')
            continue
        (directory / 'task2b-instruction.txt').write_text(instruction + '\n', encoding='utf-8')
        candidate.replace(directory / 'task2b-plan.yaml')
        temp = submitted.with_suffix('.tmp')
        temp.write_text(json.dumps(tasks, ensure_ascii=True), encoding='utf-8')
        temp.replace(submitted)
        print('Submitted / 计划已提交。')
        return True
    return False


def main(directory, url):
    if not (directory / 'task2b-ready').is_file() or (directory / 'mission-result.json').exists():
        raise ValueError('Task 2B is not accepting instructions')
    settings = json.loads((directory / 'mission-runtime.json').read_text())
    targets = [t for t in settings['required_targets'] if t['type'] == 'single' or settings['cooperative']]
    rounds = round_directories(directory)
    if not rounds:
        raise ValueError('The running coordinator must be restarted with multi-round Task 2B support')
    history = setup_line_editing(rounds)
    number = int(rounds[-1].name.rsplit('-', 1)[1])
    while not (directory / 'mission-result.json').exists():
        current = directory / f'task2b-round-{number}'
        current.mkdir(exist_ok=True)
        if not (current / 'task2b-submitted.json').exists() and not submit_round(
                current, directory, url, settings, targets, history=history):
            return
        print('Enter another instruction to interrupt and replace unfinished work / 可输入新指令中断并替换未完成任务', flush=True)
        number += 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--url', required=True)
    args = parser.parse_args()
    try:
        main(args.directory, args.url)
    except (OSError, EOFError, ValueError) as error:
        parser.exit(1, f'{error}\n')
