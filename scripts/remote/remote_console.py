#!/usr/bin/env python3
"""HTTP-only operator console. R1 owns inference, validation and task files."""
import argparse
import json
from pathlib import Path
import sys
import time
import unicodedata
from http.client import HTTPException
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request, urlopen


def safe_text(text):
    return ''.join(c if c.isprintable() or c in '\n\t' else repr(c)[1:-1] for c in text)


class Client:
    def __init__(self, url, token, session):
        self.url, self.token, self.session = url.rstrip('/'), token, session

    def call(self, body=None, **query):
        endpoint = '/commands'
        data = None
        if body is None:
            endpoint += '?' + urlencode(dict(session=self.session, **query))
        else:
            data = json.dumps(dict(session=self.session, **body)).encode('utf-8')
        request = Request(self.url + endpoint, data=data, headers={
            'Authorization': 'Bearer ' + self.token, 'Content-Type': 'application/json'})
        try:
            with urlopen(request, timeout=15) as response:
                return json.load(response)
        except HTTPError as error:
            with error:
                try:
                    detail = json.load(error)['error']
                except (ValueError, KeyError):
                    detail = error.reason
            raise ValueError(f'HTTP {error.code}: {detail}') from error
        except HTTPException as error:
            # Truncated/malformed replies are transport interruptions; callers retry OSError.
            raise ConnectionError(f'Incomplete HTTP reply: {error!r}') from error

    def wait(self, request_id):
        offset, shown = 0, False
        content = []
        disconnected = False
        while True:
            try:
                item = self.call(request_id=request_id, offset=offset)
                if disconnected:
                    print('\nReconnected / 已重新连接', flush=True)
                disconnected = False
            except OSError:
                if not disconnected:
                    print('\nDisconnected; retrying / 连接中断，正在重试', flush=True)
                disconnected = True
                time.sleep(1)
                continue
            for event in item['events']:
                if event['kind'] == 'content':
                    content.append(event['text'])
                elif event['kind'] == 'reasoning_content':
                    if not shown:
                        print('\nR1 reasoning / R1 思考', flush=True)
                        shown = True
                    print(safe_text(event['text']), end='', flush=True)
            offset = item['offset']
            if item['status'] not in ('running', 'activating') and offset == item['total']:
                if shown:
                    print(flush=True)
                item['generated_content'] = ''.join(content)
                return item
            time.sleep(.2)


class Editor:
    """Use terminal-aware line editing and history, without hand-written redraws."""
    def __init__(self, history):
        self.history = list(history)
        self.session = self.confirm_session = None
        interactive = sys.stdin.isatty() or (sys.platform == 'win32' and sys.stdout.isatty())
        if interactive:
            try:
                from prompt_toolkit import PromptSession
                from prompt_toolkit.history import InMemoryHistory, DummyHistory
                from prompt_toolkit.key_binding import KeyBindings
            except ImportError as error:
                raise ValueError('Install console editing support: python -m pip install "prompt_toolkit==3.0.43"') from error
            bindings = KeyBindings()

            @bindings.add('c-h', eager=True)
            @bindings.add('backspace', eager=True)
            def backspace(event):
                buffer = event.current_buffer
                if buffer.selection_state:
                    buffer.cut_selection()
                else:
                    buffer.delete_before_cursor(count=1)

            @bindings.add('home', eager=True)
            @bindings.add('c-home', eager=True)
            @bindings.add('c-a', eager=True)
            def home(event):
                event.current_buffer.cursor_position = 0

            @bindings.add('end', eager=True)
            @bindings.add('c-end', eager=True)
            @bindings.add('c-e', eager=True)
            def end(event):
                event.current_buffer.cursor_position = len(event.current_buffer.text)

            @bindings.add('delete', eager=True)
            def delete(event):
                event.current_buffer.delete(count=1)

            self.session = PromptSession(history=InMemoryHistory(self.history),
                                         enable_history_search=False, key_bindings=bindings)
            self.confirm_session = PromptSession(history=DummyHistory(), key_bindings=bindings)

    def read(self, prompt, *, remember=True):
        session = self.session if remember else self.confirm_session
        text = session.prompt(prompt) if session is not None else input(prompt)
        # Accept ordinary digits and decimal digits entered by an Arabic IME.
        text = ''.join(str(unicodedata.decimal(c)) if c.isdecimal() else c for c in text)
        if remember and text.strip() and (not self.history or self.history[-1] != text):
            self.history.append(text)
        return text


def show_plan(item):
    """Separate model output from retained tasks and the requested changes."""
    plan = item.get('plan')
    if plan is None and item.get('generated_content'):
        try:
            plan = json.loads(item['generated_content'])
        except ValueError:
            print('\nLLM generated result / LLM 生成结果')
            print(safe_text(item['generated_content']))
            return
    if plan is None:
        return
    print('\nLLM generated result / LLM 生成结果')
    print(safe_text(json.dumps(plan, ensure_ascii=False, indent=2)))
    if item.get('status') != 'ready':
        return
    tasks = item.get('tasks') or []
    changed_ids = {t['target_id'] for t in plan.get('tasks', [])}
    retained = [t for t in tasks if t['target_id'] not in changed_ids]
    changed = [t for t in tasks if t['target_id'] in changed_ids]

    def describe(task):
        participants = task.get('required_robots') or []
        operation = task.get('operation', 'rescue')
        kind = task.get('kind', task.get('rescue_type', ''))
        text = f"  Target / 目标 {task['target_id']} · {operation}"
        if kind:
            text += ' · ' + kind
        text += ' · ' + (', '.join(participants) if participants else 'automatic allocation / 自动分配')
        if task.get('requires_success'):
            text += ' · after / 前置 ' + ', '.join(map(str, task['requires_success']))
        if task.get('repeat_of') is not None:
            text += f" · repeat of / 重复目标 {task['repeat_of']}"
        adjusted = task.get('location_adjusted')
        if isinstance(adjusted, dict):
            text += (f" · moved to free point / 已移到空闲点 arena ({adjusted.get('x')}, {adjusted.get('y')}),"
                     f" {adjusted.get('moved_m')} m")
        return safe_text(text)

    print('\nRetained tasks / 保留任务（不代表重新执行）')
    print('\n'.join(map(describe, retained)) or '  None / 无')
    print('\nChanges / 变更任务')
    changes = []
    action = plan.get('action', 'assign')
    if action == 'replace_all':
        changes.append('  Replace all unfinished tasks / 替换全部未完成任务')
    if plan.get('cancel_robots'):
        changes.append('  Cancel robot assignments / 取消机器人任务: ' + ', '.join(plan['cancel_robots']))
    if plan.get('cancel_targets'):
        changes.append('  Cancel targets / 取消目标任务: ' + ', '.join(map(str, plan['cancel_targets'])))
    for key, label in (('enable_robots', 'Enable robots / 启用机器人'),
                       ('disable_robots', 'Disable robots / 停用机器人')):
        if plan.get(key):
            changes.append('  ' + label + ': ' + ', '.join(plan[key]))
    changes.extend(describe(t) for t in changed)
    print(safe_text('\n'.join(changes)) or '  None / 无')
    print('\nValidated on R1 / R1 校验通过。', flush=True)


def wait_ready(client):
    previous=None
    while True:
        try:status=client.call(dict(operation='console_status'))
        except OSError:
            status=dict(state='waiting',reason='Command service disconnected; retrying')
        key=(status['state'],status['reason'])
        if key!=previous:
            print(safe_text(status['reason']),flush=True)
            previous=key
        if status['state']=='ready':return True
        if status['state'] in ('disabled','finished'):return False
        time.sleep(1)


def main(client, *, wait_for_stage=False):
    if wait_for_stage and not wait_ready(client):return
    state = client.call()
    editor = Editor(state['instructions'])
    pending = state['pending']
    while True:
        if pending is None:
            instruction = editor.read('Task 2B instruction / 救援指令 (:quit to finish, Enter to close): ')
            if not instruction.strip():
                return
            if instruction.strip() == ':quit':
                client.call(dict(operation='finish'))
                print('Finished / 已结束指令输入。')
                return
            pending = client.call(dict(operation='infer', instruction=instruction))['request_id']
        print(f'Request / 请求: {pending}', flush=True)
        item = client.wait(pending)
        show_plan(item)
        if item['status'] == 'ready':
            confirm = editor.read('Execute these changes? / 执行这些变更？ [y/N] ', remember=False).strip().lower() == 'y'
            result = client.call(dict(operation='confirm' if confirm else 'cancel', request_id=pending))
            if result['status'] == 'confirming':
                print('Activating robots / 正在启用机器人…', flush=True)
                while True:
                    job = client.call(dict(operation='runtime_status', job_id=result['job_id']))
                    if job['status'] != 'running':
                        if job['status'] == 'failed':
                            raise ValueError(job['error'])
                        result = job['result']
                        break
                    time.sleep(.5)
            print('Submitted / 计划已提交。' if result['status'] == 'confirmed' else 'Cancelled / 已取消。')
        elif item.get('error'):
            print('Plan rejected / 计划未提交: ' + safe_text(item['error']), file=sys.stderr)
        pending = None


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', required=True)
    parser.add_argument('--url', required=True)
    parser.add_argument('--token-file', type=Path, required=True)
    parser.add_argument('--wait-for-stage',action='store_true')
    args = parser.parse_args()
    try:
        token = args.token_file.read_text(encoding='utf-8').strip()
        if not token:
            raise ValueError('Empty credential')
        main(Client(args.url, token, args.session),wait_for_stage=args.wait_for_stage)
    except (OSError, ValueError, EOFError, KeyboardInterrupt) as error:
        parser.exit(1, f'{safe_text(str(error))}\n')
