#!/usr/bin/env python3
"""Stream R1 responses and submit one validated plan at a time."""
import argparse
import json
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
            turns.append((instruction, reply, {'status': status}))

        submitted = folder / 'task2b-instruction.txt'
        if turns and (folder / 'task2b-submitted.json').is_file() and submitted.is_file():
            accepted = submitted.read_text(encoding='utf-8').strip()
            for instruction, _, outcome in reversed(turns):
                if instruction == accepted and outcome['status'] == 'plan not dispatched':
                    outcome['status'] = 'dispatched'
                    result = folder / 'result.json'
                    if result.is_file():
                        try:
                            outcome['states'] = json.loads(result.read_text(encoding='utf-8'))['states']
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


def read_stream(response, display, record=None):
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


def resolve_plan(url, instruction, targets, names, *, turns=(), display=False, record=None):
    try:
        instruction.encode('utf-8', errors='strict')
    except UnicodeEncodeError as error:
        raise ValueError('Invalid terminal input encoding / 终端输入编码无效，请重新粘贴整行') from error
    request = json.loads(Path(__file__).with_name('task2b-example-request.json').read_text())
    lookup = ', '.join(
        f"{names.get(str(t['id']), str(t['id']))} = {t['id']} ({t['type']})" for t in targets
    )
    request['messages'][0]['content'] = (
        'You are planning a robot rescue mission. Generate a rescue task dependency graph '
        'in JSON from the user instruction.\n\n'
        f'Available targets:\n{lookup}\n\n'
        '1. Use the list to distinguish single-robot rescue targets from cooperative rescue targets.\n'
        '2. Identify the subset requested in the latest user instruction. Use conversation history '
        'to resolve references to earlier turns. Include each requested target exactly once.\n'
        '3. For each target, list the direct prerequisites that must succeed before it can start. '
        'Use numeric IDs in target_id and requires_success. Use [] for no prerequisites. '
        'Add dependencies within a group only if the user explicitly specifies an order.\n\n'
        'Example\n'
        'Available targets: T1=1, T2=2, and T3=3 are single-robot rescue targets. '
        'TC1=10 and TC2=11 are cooperative rescue targets.\n'
        'User instruction: Rescue T1 and T2 first. After both succeed, rescue TC1. '
        'T3 can be rescued independently. Do not schedule TC2.\n'
        'Output:\n'
        '{"tasks":[{"target_id":1,"requires_success":[]},{"target_id":2,"requires_success":[]},'
        '{"target_id":3,"requires_success":[]},{"target_id":10,"requires_success":[1,2]}]}\n\n'
        'Check the target set and prerequisites once. Once they are determined, '
        'immediately output the final result. Output JSON only.'
    )
    request['messages'][1:] = history_messages(turns, instruction)
    request['stream'] = True
    headers = {'Content-Type': 'application/json', 'Accept': 'text/event-stream'}
    key_file = ROOT / 'runtime/r1-api.key'
    key = os.environ.get('EDGEAI_R1_API_KEY') or (key_file.read_text().strip() if key_file.is_file() else '')
    if key:
        headers['Authorization'] = 'Bearer ' + key
    req = urllib.request.Request(url.rstrip('/') + '/v1/chat/completions',
                                 data=json.dumps(request, ensure_ascii=False).encode('utf-8'), headers=headers)
    direct = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with direct.open(req, timeout=480) as response:
            return read_stream(response, display, record)
    except urllib.error.HTTPError as error:
        with error:
            try:
                detail = json.loads(error.read(4096))['error']['message']
            except (ValueError, KeyError, TypeError):
                detail = error.reason
        raise ValueError(f'R1 HTTP {error.code}: {detail}') from error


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
                                turns=previous_turns(run), display=True, record=record)
            candidate.write_text(json.dumps(plan, indent=2), encoding='utf-8')
            tasks = load_task2b_plan(candidate, targets)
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
    targets = [t for t in settings['required_targets'] if t['type'] == 'normal' or settings['cooperative']]
    rounds = round_directories(directory)
    if not rounds:
        raise ValueError('The running coordinator must be restarted with multi-round Task 2B support')
    history = setup_line_editing(rounds)
    number = int(rounds[-1].name.rsplit('-', 1)[1])
    while not (directory / 'mission-result.json').exists():
        current = directory / f'task2b-round-{number}'
        if not current.is_dir():
            time.sleep(.25)
            continue
        if not (current / 'task2b-submitted.json').exists() and not submit_round(
                current, directory, url, settings, targets, history=history):
            return
        result = current / 'result.json'
        while not result.exists() and not (directory / 'mission-result.json').exists():
            time.sleep(.25)
        if result.exists():
            summary = json.loads(result.read_text())
            states = ', '.join(f'{task}: {status}' for task, status in summary['states'].items())
            print(f'Round {number} finished / 第 {number} 轮结束：{states}', flush=True)
            if summary.get('paused'):
                print(f"Mission paused / 任务暂停：{summary['reason']}", flush=True)
                return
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
