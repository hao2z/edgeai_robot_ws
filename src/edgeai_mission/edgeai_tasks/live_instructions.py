"""Apply Task 2B changes to the running dispatcher, retaining unrelated actions."""
import json
import time

from edgeai_tasks.instruction_plan import prepare_instruction
from edgeai_tasks.rescue_policy import select_goal


class LiveInstructions:
    def apply_live_instruction(self):
        if not self.c.get('instruction_tasks'):
            return
        wall=time.monotonic()
        if wall<getattr(self,'next_instruction_poll',0.):return
        self.next_instruction_poll=wall+.2
        path=self.directory/'task2b-live-update.json'
        if not path.exists():return
        update=json.loads(path.read_text())
        revision=update['revision']
        if revision<=getattr(self,'instruction_revision',self.c.get('instruction_options',{}).get('revision',0)):
            return
        tasks=update['tasks']
        prepared=prepare_instruction(self.c,tasks)
        specs=prepared['instruction_tasks']
        tasks=list(specs.values())  # map_goal exists only in the prepared copy.
        changed=set(update.get('changed_target_ids',[]))
        reinforced=set(update.get('reinforced_target_ids',[]))
        removed={int(i) for i in self.c['instruction_tasks']} - {t['target_id'] for t in tasks}
        stop=removed | (changed-reinforced)
        forced=set(update.get('cancel_robots',[])) | set(update.get('replace_robots',[]))
        completed=self.completed_target_ids()
        reassigned={r:t['target_id'] for t in tasks if t['target_id'] in changed
            and all(int(d.removeprefix('target_')) in completed for d in t.get('requires_success',[]))
            for r in t.get('required_robots',[])}
        for marker,context in self.cooperative_targets.items():
            if any(r in forced or (r in reassigned and marker!=reassigned[r])
                   for r in context['cooperative_goals']):
                stop.add(marker)
        # Install the fence BEFORE requesting cancellation. The main tick keeps
        # pumping terminal futures, but cannot redispatch the old assignments.
        self.instruction_blocked_targets=stop
        self.instruction_blocked_robots=forced | set(reassigned)
        waiting=False
        for robot,entry in list(self.pending.items()):
            if entry['goal']['target_id'] in stop or robot in forced or (robot in reassigned and entry['goal']['target_id']!=reassigned[robot]):
                self._cancel(entry,'target_updated');waiting=True
        if waiting:return  # Unaffected targets continue ticking below in the caller.
        for robot,entry in list(self.held_assignments.items()):
            if entry['goal']['target_id'] in stop or robot in forced or (robot in reassigned and entry['goal']['target_id']!=reassigned[robot]):
                self.release(robot)
        self.c=prepared
        # Only an explicit new assignment invalidates an earlier completion.
        options=self.c.get('instruction_options',{})
        if 'completed_target_ids' in options:
            options['completed_target_ids']=[i for i in options['completed_target_ids'] if i not in changed]
        self.required={t['id']:t['type'] for t in prepared['required_targets']}
        self.requested={t['target_id'] for t in tasks}
        registry=prepared['instruction_registry']
        for child in self.children.values():
            child.node.rescue_target_registry=registry
            child.node.c['allowed_target_ids']=list(self.requested)
        for marker in removed:
            self.remaining.pop(marker,None)
            context=self.cooperative_targets.pop(marker,None)
            if context:
                if context['joint'].node.executor is not None:context['joint'].node.executor.remove_node(context['joint'].node)
                self.data_nodes.remove(context['joint'].node)
                context['joint'].node.destroy_node()
        for marker in changed:
            self.completed.pop(marker,None);self.skipped.pop(marker,None)
            self.waiting_since.pop(marker,None)
        if hasattr(self,'policy'):
            for history in (self.policy.history,self.policy.arrivals):
                for robot,rows in history.items():
                    history[robot]=[h for h in rows if h['goal'].get('target_id') not in changed]
        # Explicit cancellation keeps a vehicle stopped until a subsequent
        # assignment or enable instruction, without disabling its ROS runtime.
        self.instruction_stopped_robots=(getattr(self,'instruction_stopped_robots',set()) |
            set(update.get('cancel_robots',[]))) - set(update.get('replace_robots',[])) - set(reassigned)
        for marker,context in self.cooperative_targets.items():
            for robot in list(context['cooperative_goals']):
                if robot in forced or (robot in reassigned and marker!=reassigned[robot]):
                    context['cooperative_goals'].pop(robot,None)
                    context['cooperative_arrivals'].discard(robot)
                    context['joint_started']=False
                    context['joint'].reset_dwell()
        for task in tasks:
            marker=task['target_id']
            if task['kind']=='single':
                if marker not in self.completed_target_ids() and marker not in self.skipped:
                    node=self.children[self.robots[0]].node
                    config=dict(node.c,target_id=marker,target_types={str(t['id']):t['type'] for t in prepared['required_targets']})
                    self.remaining[marker]=(task['map_goal'] if task['operation']=='navigate' else select_goal(config,registry))
                if marker in self.cooperative_targets:
                    context=self.cooperative_targets.pop(marker)
                    if context['joint'].node.executor is not None:context['joint'].node.executor.remove_node(context['joint'].node)
                    self.data_nodes.remove(context['joint'].node)
                    context['joint'].node.destroy_node()
                continue
            self.remaining.pop(marker,None)
            if marker in self.completed_target_ids():
                continue
            if marker not in self.cooperative_targets:
                self.add_cooperative_context(marker)
            context=self.cooperative_targets[marker]
            node=context['joint'].node
            node.targets=registry
            if marker in changed:
                node.c.update({k:v for k,v in task.items() if k in ('radius_m','dwell_s')})
                node.c['required_robot_count']=task.get('robot_count',2)
                context['joint_started']=False
                context['joint'].reset_dwell()
                if marker not in reinforced:
                    context['cooperative_goals'].clear();context['cooperative_arrivals'].clear()
                else:
                    # A single rescue can become a group operation without canceling its path.
                    for robot,entry in list(self.held_assignments.items()):
                        if entry['goal']['target_id']!=marker:continue
                        self.held_assignments.pop(robot)
                        entry['goal']['cooperative']=True
                        context['cooperative_goals'][robot]=entry['goal']
                        if robot not in self.pending:context['cooperative_arrivals'].add(robot)
                ready=all(int(str(d).removeprefix('target_')) in self.completed_target_ids()
                          for d in task.get('requires_success',[]))
                if context['cooperative_id'] is None and ready:
                    # Initialize the deadline/target once, then preserve the retained slots.
                    self.cooperative_ids.append(marker)
                    with self.target_context(marker):self.start_cooperative_target(self.now())
                elif not ready and marker not in reinforced:
                    # "Then"-ordered work waits for its prerequisite, even when this
                    # target was already selected (sim 2026-12-16: target 1 started
                    # with robot1/robot4 before its prerequisite target 3).
                    context['cooperative_id']=None
        self.cooperative_ids=[t['target_id'] for t in tasks if t['kind']=='cooperative'
            and t['target_id'] not in self.completed_target_ids() and t['target_id'] not in self.skipped
            and self.cooperative_targets[t['target_id']]['cooperative_id'] is None]
        self.instruction_revision=revision
        self.instruction_blocked_targets=set()
        self.instruction_blocked_robots=set()
        self.event('INSTRUCTION_UPDATE_APPLIED',revision=revision,changed_target_ids=sorted(changed),
                   canceled_target_ids=sorted(removed))
        ack=self.directory/'task2b-live-update-applied.json'
        temporary=ack.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(revision=revision,success=True)))
        temporary.replace(ack)
