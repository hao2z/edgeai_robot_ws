#!/usr/bin/env python3
"""HTTP-only operator console. R1 owns inference, validation and task files."""
import argparse
import json
from pathlib import Path
import sys
import time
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

    def wait(self, request_id):
        offset, shown = 0, None
        labels = {'reasoning_content': 'R1 reasoning / R1 思考', 'content': 'R1 generated plan / R1 生成内容'}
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
                if shown != event['kind']:
                    shown = event['kind']
                    print('\n' + labels.get(shown, 'R1 output'), flush=True)
                print(safe_text(event['text']), end='', flush=True)
            offset = item['offset']
            if item['status'] not in ('running', 'activating') and offset == item['total']:
                print(flush=True)
                return item
            time.sleep(.2)


class Editor:
    """Readline on Unix; native Windows editing with the same up/down history."""
    def __init__(self, history):
        self.history = list(history)
        self.readline = None
        if sys.stdin.isatty():
            try:
                import readline
                self.readline = readline
                readline.set_auto_history(False)
                for line in self.history:
                    readline.add_history(line)
            except ImportError:
                pass

    def read(self, prompt):
        if self.readline is not None or sys.platform != 'win32' or not sys.stdin.isatty():
            text = input(prompt)
        else:
            import msvcrt
            text, cursor, index, draft = '', 0, len(self.history), ''
            print(prompt, end='', flush=True)
            while True:
                key = msvcrt.getwch()
                if key in ('\r', '\n'):
                    print()
                    break
                if key == '\x03':
                    raise KeyboardInterrupt
                if key == '\x1a':
                    raise EOFError
                if key in ('\x00', '\xe0'):
                    code = msvcrt.getwch()
                    if code in ('H', 'P'):
                        if index == len(self.history):
                            draft = text
                        index = max(0, min(len(self.history), index + (-1 if code == 'H' else 1)))
                        text = self.history[index] if index < len(self.history) else draft
                        cursor = len(text)
                    elif code == 'K':
                        cursor = max(0, cursor - 1)
                    elif code == 'M':
                        cursor = min(len(text), cursor + 1)
                    elif code == 'G':
                        cursor = 0
                    elif code == 'O':
                        cursor = len(text)
                    elif code == 'S':
                        text = text[:cursor] + text[cursor + 1:]
                elif key == '\b':
                    if cursor:
                        text = text[:cursor - 1] + text[cursor:]
                        cursor -= 1
                elif key.isprintable():
                    text = text[:cursor] + key + text[cursor:]
                    cursor += 1
                print('\r\x1b[2K' + prompt + text, end='', flush=True)
                if cursor < len(text):
                    print(f'\x1b[{len(text) - cursor}D', end='', flush=True)
        if text.strip() and (not self.history or self.history[-1] != text):
            self.history.append(text)
            if self.readline is not None:
                self.readline.add_history(text)
        return text


def main(client):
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
        if item['status'] == 'ready':
            print('Validated on R1 / R1 校验通过。')
            print(safe_text(json.dumps(item['tasks'], ensure_ascii=False, indent=2)))
            confirm = input('Execute this plan? / 执行此计划？ [y/N] ').strip().lower() == 'y'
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
    args = parser.parse_args()
    try:
        token = args.token_file.read_text(encoding='utf-8').strip()
        if not token:
            raise ValueError('Empty credential')
        main(Client(args.url, token, args.session))
    except (OSError, ValueError, EOFError, KeyboardInterrupt) as error:
        parser.exit(1, f'{safe_text(str(error))}\n')
