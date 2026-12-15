"""Merge instruction changes without discarding unrelated rescue work."""
from copy import deepcopy


def raw_task(task):
    row = {k: deepcopy(v) for k, v in task.items()
           if k in ('target_id', 'robots', 'operation', 'location', 'robot_count',
                    'required_robots', 'radius_m', 'dwell_s', 'repeat_of')}
    row['rescue_type'] = task['kind']
    row['requires_success'] = [int(str(d).removeprefix('target_')) for d in task['requires_success']]
    return row


def merge_instruction(plan, previous, participants, manifest, *, completed=(), robot_names=()):
    # Completion consumes work. Keep its outcome in audit logs, not in the
    # next command's active plan; fulfilled dependencies are consumed with it.
    completed=set(completed)
    # Reinforcing a completed task re-opens it: its location and participants
    # still come from the consumed record.
    finished={task['target_id']:task for task in previous if task['target_id'] in completed}
    previous=[dict(task,requires_success=[d for d in task['requires_success']
                if int(str(d).removeprefix('target_')) not in completed])
              for task in previous if task['target_id'] not in completed]
    action = plan.get('action', 'assign' if 'mode' not in plan else None)
    mode = 'replace' if action == 'replace_all' else plan.get('mode', 'merge')
    if mode not in ('merge', 'replace'):
        raise ValueError('Instruction mode must be merge or replace')
    cancel = list(plan.get('cancel_targets', []))
    stopped = set(plan.get('cancel_robots', []))
    assigned = {r for task in plan['tasks'] for r in task.get('required_robots', [])
                if task.get('update', 'assign') != 'reinforce'} if action == 'assign' else set()
    affected = stopped | assigned
    mentioned = {t['target_id'] for t in plan['tasks']}
    # Scoped replacement removes former work owned by the named vehicles, never
    # unrelated work. For a group task, stopping a participant cancels that group.
    for task in previous:
        marker = task['target_id']
        owners = set(task.get('required_robots', [])) | set(participants.get(marker, []))
        if owners & affected and marker not in completed and marker not in mentioned and marker not in cancel:
            cancel.append(marker)
    if (not isinstance(cancel, list) or any(type(i) is not int or i not in manifest for i in cancel)
            or len(cancel) != len(set(cancel))):
        # Virtual targets from preceding instructions are also in the active plan.
        known = set(manifest) | {t['target_id'] for t in previous}
        if not isinstance(cancel, list) or any(type(i) is not int or i not in known for i in cancel) or len(cancel) != len(set(cancel)):
            raise ValueError('cancel_targets must contain unique known target IDs')
    rows = {t['target_id']: raw_task(t) for t in previous} if mode == 'merge' else {}
    changed = []
    for task in plan['tasks']:
        marker = task['target_id']
        if marker in changed or marker in cancel:
            raise ValueError('Duplicate or canceled target in instruction')
        changed.append(marker)
        if task.get('update', 'assign') == 'reinforce':
            if task.get('operation', 'rescue') != 'rescue' or 'location' in task:
                raise ValueError('Reinforcement requires an existing rescue target')
            old = rows.get(marker)
            if old is None and marker in finished:
                old = raw_task(dict(finished[marker], requires_success=[]))
            if old is None:
                if marker not in manifest:
                    raise ValueError('Reinforcement target is unknown')
                old = dict(target_id=marker, rescue_type=manifest[marker], requires_success=[])
            row = deepcopy(old)
            count = old.get('robot_count', 2 if old['rescue_type'] == 'cooperative' else 1)
            if 'robot_count' in task and 'additional_robots' in task:
                raise ValueError('Use robot_count or additional_robots, not both')
            count = task.get('robot_count', count + task.get('additional_robots', 1))
            required = list(dict.fromkeys(old.get('required_robots', []) +
                            participants.get(marker, []) + task.get('required_robots', [])))
            row.update({k: deepcopy(v) for k,v in task.items()
                        if k not in ('update', 'additional_robots', 'rescue_type')})
            row.update(robot_count=count, required_robots=required,
                       rescue_type='cooperative' if count > 1 else 'single')
            rows[marker] = row
        else:
            rows[marker] = deepcopy(task)
    # Dependent unfinished work cannot retain dangling prerequisite IDs after
    # cancellation. New explicit tasks still undergo normal dependency checks.
    dependent=[]
    while True:
        blocked=[marker for marker,row in rows.items() if marker not in cancel
                 and marker not in mentioned and marker not in completed
                 and set(row.get('requires_success',[])) & set(cancel)]
        if not blocked:break
        dependent.extend(blocked);cancel.extend(blocked)
    for marker in cancel:
        rows.pop(marker, None)
    if stopped and robot_names:
        for marker, row in rows.items():
            if marker not in completed:
                row['robots'] = [r for r in row.get('robots') or robot_names if r not in stopped]
                count=row.get('robot_count',2 if row.get('rescue_type')=='cooperative' else 1)
                if len(row['robots'])<count:
                    raise ValueError('Stopping these robots leaves insufficient participants; cancel the target explicitly')
    result = {k:deepcopy(v) for k,v in plan.items()
              if k not in ('tasks', 'cancel_targets', 'cancel_robots', 'action')}
    result['mode'] = mode
    result['tasks'] = list(rows.values())
    return result, dict(mode=mode, changed_target_ids=changed, cancel_targets=cancel,
                        canceled_dependency_targets=dependent,
                        cancel_robots=sorted(stopped), replace_robots=sorted(assigned),
                        reinforced_target_ids=[t['target_id'] for t in plan['tasks'] if t.get('update')=='reinforce'])
