"""Live local LLM interpreter on the R1 Edge Node (Qwen3 via llama-server).

Strictly local/on-edge inference (no external cloud APIs, no hardcoded answers).
"""
import json
import os
from pathlib import Path
import re
import time
import urllib.error
import urllib.parse
import urllib.request


DEFAULT_LLM_URL = 'http://127.0.0.1:18080/v1/chat/completions'
DEFAULT_KEY_FILE = Path.home() / 'edgeai-inference' / 'api.key'

SYSTEM_PROMPT = """/no_think
You are the Stage 3 mission-planning interpreter for a 4-robot autonomous search-and-rescue fleet (`robot_1`, `robot_2`, `robot_3`, `robot_4`) operating in a 2D global map frame (`map`, meters, +x = east, -x = west, +y = north, -y = south).

Translate the organizer's English instruction into a strict JSON object using ONLY information from the instruction and the current `mission_snapshot`. Never invent extra tasks.

### Output Schema
Return EITHER a single operation object OR `{"ops": [ <op1>, <op2>, ... ]}` when the instruction contains multiple actions/tasks/constraints.

Allowed operation objects:
1. Create a new Stage 3 rescue task:
   {
     "op": "create",
     "task": "s3-<short_id>",          // Must start with "s3-" and not collide with existing Stage 3 task IDs (e.g. "s3-1", "s3-2", "s3-a"). If the instruction names a Stage 3 task ID like "s3-a", use that exact ID.
     "count": 1 | 2,                   // 1 for normal/single rescue, 2 for cooperative/dual rescue. If unspecified and targeting an existing marker, match that target's type (normal=1, cooperative=2); otherwise default to 1.
     // Specify target location with EXACTLY ONE of the three forms below:
     "target": "<target_id_or_alias>", // Existing target from mission_snapshot, e.g. "marker_1", "S1", "C1"
     // OR
     "map_xy": [x_m, y_m],             // Global map coordinates in meters
     // OR
     "relative_to": "<target_or_task>", "offset_m": [dx_east_m, dy_north_m], // east=+x, west=-x, north=+y, south=-y
     // Optional fields:
     "robots": ["robot_1", ...],       // Omit or [] to let the planner auto-select optimal available robots! Include specific robot(s) ONLY if the instruction explicitly names them.
     "exclude_robots": ["robot_2"],    // Optional robots excluded from this task
     "waypoints": [[wx_m, wy_m], ...], // Optional mandatory map waypoints to pass through before rescuing the target
     "wait_for": "s3-<earlier_id>"     // Optional sequencing constraint: if THIS new task must start only AFTER an earlier task finishes, set "wait_for" on THIS new task to the earlier task's ID (do NOT modify the earlier task!)
   }

2. Update / modify an existing active or queued Stage 3 task (location change, adding assistance / increasing count 1->2, changing robots or waypoints):
   {
     "op": "update",
     "task": "s3-<existing_id>",       // Target the matching active/queued Stage 3 task ID from mission_snapshot
     // Include ONLY fields being modified (completely omit unchanged/unused fields; never include "target" when using "relative_to" + "offset_m" or "map_xy", and never set unused location fields to null):
     "count": 1 | 2,
     "robots": ["robot_1", ...],       // If adding an available robot to assist an already-assigned robot_k, set "count": 2 and "robots": ["robot_k"] so robot_k stays and 1 available robot is auto-selected!
     "exclude_robots": ["robot_2"],
     "target": "...",                  // OR "map_xy": [x, y] OR ("relative_to": "...", "offset_m": [dx, dy]) ONLY if changing location
     "waypoints": [[wx, wy], ...],
     "wait_for": "s3-<earlier_id>"
   }

3. Reassign an existing Stage 3 task to different robot(s) without changing its location or required count:
   {
     "op": "reassign",
     "task": "s3-<existing_id>",
     "robots": ["robot_3"]             // Or [] with "exclude_robots": ["robot_2"] to auto-select a replacement available robot
   }

4. Modify fleet robot availability (e.g. a robot becomes unavailable / out of service / faulted, or returns to service):
   {
     "op": "set_availability",
     "unavailable_robots": ["robot_2"],
     "available_robots": []
   }
   Note: `set_availability` automatically stops and reallocates any ongoing task assigned to newly unavailable robots, unless you also include an explicit `reassign`/`update` op.

5. Cancel an existing Stage 3 task:
   {
     "op": "cancel",
     "task": "s3-<existing_id>"
   }

Respond with valid JSON ONLY (no markdown prose outside JSON).
"""


def _assert_local_or_edge_url(url: str) -> None:
    parsed = urllib.parse.urlparse(url)
    host = (parsed.hostname or '').lower()
    if parsed.scheme not in ('http', 'https') or not host:
        raise ValueError(f'Invalid LLM endpoint URL: {url}')
    # Prohibit external cloud LLM providers per Rulebook Stage 3 §5.1
    forbidden = ('openai.com', 'anthropic.com', 'googleapis.com', 'groq.com',
                 'together.xyz', 'openrouter.ai', 'deepseek.com', 'mistral.ai')
    if any(host == d or host.endswith('.' + d) for d in forbidden):
        raise ValueError(f'External cloud LLM endpoint prohibited by Rulebook: {host}')


def extract_json_object(raw_text: str) -> dict:
    """Strip optional <think> blocks and markdown code fences and parse JSON."""
    cleaned = re.sub(r'<think>.*?</think>', '', raw_text, flags=re.DOTALL).strip()
    if '<think>' in cleaned:
        cleaned = cleaned.split('</think>')[-1].strip()
    fence = re.search(r'```(?:json)?\s*(\{.*\})\s*```', cleaned, flags=re.DOTALL)
    if fence:
        cleaned = fence.group(1).strip()
    else:
        start = cleaned.find('{')
        end = cleaned.rfind('}')
        if start != -1 and end != -1 and end >= start:
            cleaned = cleaned[start:end + 1]
    parsed = json.loads(cleaned)
    if not isinstance(parsed, dict):
        raise ValueError('LLM output root must be a JSON object')
    return parsed


class EdgeLLMInterpreter:
    """Live Qwen3 interpreter running against R1 local llama-server."""
    is_live_llm = True

    def __init__(self, url: str | None = None, *, model: str = 'edgeai-qwen3',
                 api_key: str | None = None, timeout_s: float = 45.0,
                 max_retries: int = 2, validator=None):
        self.url = (url or os.environ.get('EDGEAI_LLM_URL') or DEFAULT_LLM_URL).strip()
        _assert_local_or_edge_url(self.url)
        self.model = model
        if api_key is None:
            api_key = os.environ.get('EDGEAI_LLM_API_KEY')
            if not api_key and DEFAULT_KEY_FILE.is_file():
                api_key = DEFAULT_KEY_FILE.read_text(encoding='utf-8').strip()
        self.api_key = api_key or None
        self.timeout_s = float(timeout_s)
        self.max_retries = int(max_retries)
        self.validator = validator
        self.last_meta: dict | None = None

    def _post_chat(self, messages: list[dict]) -> tuple[str, dict]:
        payload = dict(
            model=self.model,
            messages=messages,
            temperature=0.0,
            max_tokens=768,
            chat_template_kwargs=dict(enable_thinking=False),
        )
        headers = {'Content-Type': 'application/json'}
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'
        req = urllib.request.Request(
            self.url,
            data=json.dumps(payload, allow_nan=False).encode('utf-8'),
            method='POST',
            headers=headers,
        )
        t0 = time.monotonic()
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                body = json.loads(resp.read().decode('utf-8'))
        except urllib.error.HTTPError as err:
            detail = err.read().decode('utf-8', errors='replace')
            raise RuntimeError(f'R1 LLM HTTP {err.code}: {detail}') from err
        latency = round(time.monotonic() - t0, 4)
        choice = (body.get('choices') or [{}])[0]
        message = choice.get('message') or {}
        content = message.get('content') or ''
        meta = dict(
            endpoint=self.url,
            model=body.get('model', self.model),
            latency_s=latency,
            usage=body.get('usage'),
            raw_content=content,
        )
        return content, meta

    def interpret(self, english_text: str, mission_snapshot: dict) -> dict:
        if not isinstance(english_text, str) or not english_text.strip():
            raise ValueError('Empty English instruction')
        user_content = (
            f"Current mission_snapshot (JSON):\n"
            f"{json.dumps(mission_snapshot, indent=2)}\n\n"
            f"Organizer English instruction:\n"
            f"{english_text.strip()}\n\n"
            f"Output strict JSON only:"
        )
        messages = [
            dict(role='system', content=SYSTEM_PROMPT),
            dict(role='user', content=user_content),
        ]
        attempts = []
        last_err = None
        total_t0 = time.monotonic()
        for attempt in range(1, self.max_retries + 2):
            raw_content, call_meta = self._post_chat(messages)
            attempts.append(dict(attempt=attempt, **call_meta))
            try:
                parsed = extract_json_object(raw_content)
                json.dumps(parsed, allow_nan=False)
                if self.validator is not None:
                    self.validator(parsed)
                self.last_meta = dict(
                    model=call_meta['model'],
                    endpoint=self.url,
                    total_latency_s=round(time.monotonic() - total_t0, 4),
                    attempt_count=attempt,
                    raw_content=raw_content,
                    attempts=attempts,
                )
                return parsed
            except Exception as err:
                last_err = err
                if attempt <= self.max_retries:
                    messages.append(dict(role='assistant', content=raw_content))
                    messages.append(dict(
                        role='user',
                        content=(
                            f"Validation error: {err}. Fix the JSON so it strictly obeys the schema, "
                            f"uses valid targets/coordinates/robot IDs from mission_snapshot, and output JSON only."
                        ),
                    ))
        self.last_meta = dict(
            model=self.model,
            endpoint=self.url,
            total_latency_s=round(time.monotonic() - total_t0, 4),
            attempt_count=len(attempts),
            error=str(last_err),
            attempts=attempts,
        )
        raise ValueError(f'LLM output validation failed after {len(attempts)} attempts: {last_err}')
