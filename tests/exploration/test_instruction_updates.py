"""Task 2B incremental changes and retention of physical assignments."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_navigation')]
from edgeai_tasks.instruction_updates import merge_instruction
from edgeai_tasks.mixed_rescue import MixedRescueUnits
from edgeai_tasks.fleet_rescue import FleetRescueUnits


class InstructionUpdates(unittest.TestCase):
    def test_target_selection_does_not_requeue_completed_rescues_or_navigation(self):
        u=object.__new__(FleetRescueUnits)
        u.c=dict(requested_target_ids=[1,2,100001],
                instruction_options=dict(completed_target_ids=[1,100001]),
                instruction_tasks={'100001':dict(operation='navigate',map_goal=dict(target_id=100001))})
        u.completed={2:dict(success=True,target_id=2)};u.remaining={};u.skipped={}
        node=NS(c=dict(goal_source='registry'),read_target_registry=Mock(return_value={}))
        u.robots=('robot1',);u.children={'robot1':NS(node=node)};u.check_owner=Mock()
        with patch('edgeai_tasks.fleet_rescue.select_goal') as select:
            self.assertEqual(u.select_targets(),dict(target_ids=[]))
            select.assert_not_called()
        self.assertFalse(u.target_ready(1));self.assertFalse(u.target_ready(2))
        u.c['instruction_tasks']['3']=dict(requires_success=['target_1','target_2'])
        self.assertTrue(u.target_ready(3))

    def test_live_update_keeps_completion_unless_target_explicitly_reassigned(self):
        for changed in ([],[100001]):
            with self.subTest(changed=changed), tempfile.TemporaryDirectory() as directory:
                u=object.__new__(MixedRescueUnits)
                u.directory=Path(directory);u.instruction_revision=1;u.robots=('robot1',)
                u.c=dict(instruction_tasks={'100001':{}},
                         instruction_options=dict(completed_target_ids=[100001]))
                u.completed={};u.skipped={};u.remaining={};u.waiting_since={}
                u.pending={};u.held_assignments={};u.cooperative_targets={};u.cooperative_ids=[]
                u.children={'robot1':NS(node=NS(c={}))};u.event=Mock()
                task=dict(id='target_100001',target_id=100001,kind='single',operation='navigate',
                          robots=[],requires_success=[],map_goal=dict(target_id=100001,x=1.,y=2.))
                prepared=dict(instruction_tasks={'100001':task},required_targets=[dict(id=100001,type='single')],
                              instruction_registry={},instruction_options=dict(completed_target_ids=[100001]))
                (u.directory/'task2b-live-update.json').write_text(json.dumps(dict(revision=2,
                    tasks=[task],changed_target_ids=changed)))
                with patch('edgeai_tasks.live_instructions.prepare_instruction',return_value=prepared):
                    u.apply_live_instruction()
                self.assertEqual(100001 in u.remaining,bool(changed))
                self.assertEqual(100001 in u.completed_target_ids(),not changed)

    def test_scoped_assignment_drops_completed_work_and_consumes_its_dependencies(self):
        previous=self.previous()
        previous[0]['required_robots']=['robot1']
        previous[1]['requires_success']=['target_1']
        previous.append(dict(id='target_2',target_id=2,kind='single',operation='rescue',
                             robots=[],requires_success=[],required_robots=['robot1']))
        plan=dict(action='assign',tasks=[dict(target_id=3,requires_success=[],required_robots=['robot1'])])
        effective,delta=merge_instruction(plan,previous,{}, {1:'single',2:'single',3:'single',10:'cooperative'},completed={1})
        self.assertEqual({t['target_id'] for t in effective['tasks']},{3,10})
        self.assertEqual(next(t for t in effective['tasks'] if t['target_id']==10)['requires_success'],[])
        self.assertEqual(delta['replace_robots'],['robot1'])

    def test_stop_robot_removes_its_group_preserving_unrelated_tasks(self):
        effective,delta=merge_instruction(dict(action='cancel_robot',cancel_robots=['robot2'],tasks=[]),
            self.previous(),{10:['robot2','robot3']},{1:'single',10:'cooperative'},
            robot_names=['robot1','robot2','robot3'])
        self.assertEqual([t['target_id'] for t in effective['tasks']],[1])
        self.assertEqual(effective['tasks'][0]['robots'],['robot1','robot3'])
        self.assertEqual(delta['cancel_robots'],['robot2'])

    def test_explicit_new_assignment_can_repeat_a_completed_target(self):
        plan=dict(tasks=[dict(target_id=1,requires_success=[],required_robots=['robot2'])])
        effective,delta=merge_instruction(plan,self.previous(),{}, {1:'single',10:'cooperative'},completed={1})
        repeated=next(t for t in effective['tasks'] if t['target_id']==1)
        self.assertEqual(repeated['required_robots'],['robot2'])
        self.assertEqual(delta['changed_target_ids'],[1])

    def test_cancel_prerequisite_also_cancels_its_unfinished_dependents(self):
        previous=self.previous();previous[1]['requires_success']=['target_1']
        effective,delta=merge_instruction(dict(action='cancel_target',cancel_targets=[1],tasks=[]),
            previous,{}, {1:'single',10:'cooperative'})
        self.assertEqual(effective['tasks'],[])
        self.assertEqual(delta['canceled_dependency_targets'],[10])

    def test_live_update_fences_old_target_until_terminal_then_uses_prepared_navigation_goal(self):
        with tempfile.TemporaryDirectory() as directory:
            u=object.__new__(MixedRescueUnits)
            u.directory=Path(directory);u.instruction_revision=1;u.robots=('robot1','robot2')
            u.c=dict(instruction_tasks={'1':{}},instruction_options={})
            old=dict(goal=dict(target_id=1),record=dict(state='ACTIVE'))
            u.pending={'robot1':old};u.held_assignments={'robot1':old}
            u.remaining={1:{}};u.completed={};u.skipped={};u.waiting_since={1:0}
            u.cooperative_ids=[];u.cooperative_targets={}
            u.children={r:NS(node=NS(c={})) for r in u.robots}
            u._cancel=Mock();u.event=Mock();u.release=Mock(side_effect=lambda r:u.held_assignments.pop(r))
            task=dict(id='target_100001',target_id=100001,kind='single',operation='navigate',
                      robots=[],required_robots=['robot1'],requires_success=[])
            goal=dict(target_id=100001,x=1.,y=2.,yaw=0.)
            prepared=dict(instruction_tasks={'100001':dict(task,map_goal=goal)},
                required_targets=[dict(id=100001,type='single')],instruction_registry={})
            (u.directory/'task2b-live-update.json').write_text(json.dumps(dict(revision=2,
                tasks=[task],changed_target_ids=[100001],replace_robots=['robot1'])))
            with patch('edgeai_tasks.live_instructions.prepare_instruction',return_value=prepared):
                u.apply_live_instruction()
                self.assertEqual(u.instruction_revision,1)
                self.assertFalse(u.target_ready(1))
                self.assertFalse(u.ready_for_rescue('robot1'))
                self.assertTrue(u.target_ready(20))
                self.assertFalse((u.directory/'task2b-live-update-applied.json').exists())
                # The real future pump removes pending only on terminal result.
                u.pending.clear();u.next_instruction_poll=0.
                u.apply_live_instruction()
            self.assertEqual(u.remaining,{100001:goal})
            self.assertEqual(u.instruction_revision,2)
            self.assertEqual(u.instruction_blocked_targets,set())
            self.assertEqual(u.instruction_blocked_robots,set())
            self.assertEqual(json.loads((u.directory/'task2b-live-update-applied.json').read_text())['revision'],2)

    def previous(self):
        return [dict(id='target_1',target_id=1,kind='single',operation='rescue',robots=[],requires_success=[]),
                dict(id='target_10',target_id=10,kind='cooperative',operation='rescue',robots=[],requires_success=[])]

    def test_reinforcement_preserves_unrelated_work_and_incumbents(self):
        plan=dict(tasks=[dict(target_id=10,update='reinforce',required_robots=['robot3'],
                              additional_robots=1,requires_success=[])])
        merged,delta=merge_instruction(plan,self.previous(),{10:['robot1','robot2']},{1:'single',10:'cooperative'})
        self.assertEqual(merged['tasks'][0]['target_id'],1)
        group=merged['tasks'][1]
        self.assertEqual(group['robot_count'],3)
        self.assertEqual(group['required_robots'],['robot1','robot2','robot3'])
        self.assertEqual(delta['reinforced_target_ids'],[10])

    def test_replace_and_target_cancellation_are_explicit(self):
        merged,_=merge_instruction(dict(tasks=[],mode='replace'),self.previous(),{}, {1:'single',10:'cooperative'})
        self.assertEqual(merged['tasks'],[])
        merged,_=merge_instruction(dict(tasks=[],cancel_targets=[10]),self.previous(),{}, {1:'single',10:'cooperative'})
        self.assertEqual([t['target_id'] for t in merged['tasks']],[1])

    def test_reinforcement_keeps_previous_completion_overrides(self):
        previous=self.previous();previous[1].update(robot_count=3,radius_m=.8,dwell_s=4.)
        merged,_=merge_instruction(dict(tasks=[dict(target_id=10,update='reinforce',requires_success=[])]),
                                   previous,{}, {1:'single',10:'cooperative'})
        group=merged['tasks'][1]
        self.assertEqual((group['robot_count'],group['radius_m'],group['dwell_s']),(4,.8,4.))

    def test_live_reinforcement_keeps_navigation_futures_and_other_target(self):
        with tempfile.TemporaryDirectory() as directory:
            u=object.__new__(MixedRescueUnits)
            u.directory=Path(directory);u.instruction_revision=1;u.robots=('a','b','c')
            specs={'10':dict(target_id=10,kind='cooperative',operation='rescue',robots=[],robot_count=3)}
            u.c=dict(instruction_tasks={'10':{}},instruction_options=dict(revision=1))
            u.pending={'a':dict(goal=dict(target_id=10,cooperative=True))}
            original=u.pending['a'];u.held_assignments={'c':dict(goal=dict(target_id=1))}
            u.remaining={1:{'target_id':1}};u.completed={};u.skipped={};u.cooperative_ids=[];u.waiting_since={}
            u.children={r:NS(node=NS(c={})) for r in u.robots}
            joint=NS(node=NS(c={},targets={}),reset_dwell=Mock())
            context=dict(joint=joint,cooperative_id=10,cooperative_goals={'a':original['goal'],'b':dict(target_id=10)},
                         cooperative_arrivals={'b'},joint_started=False)
            u.cooperative_targets={10:context};u.event=Mock();u._cancel=Mock()
            prepared=dict(instruction_tasks=specs,required_targets=[dict(id=10,type='cooperative')],
                          instruction_registry=dict(targets=[]))
            (u.directory/'task2b-live-update.json').write_text(json.dumps(dict(revision=2,
                tasks=list(specs.values()),changed_target_ids=[10],reinforced_target_ids=[10])))
            with patch('edgeai_tasks.live_instructions.prepare_instruction',return_value=prepared):
                u.apply_live_instruction()
            self.assertIs(u.pending['a'],original)
            self.assertIn('c',u.held_assignments)
            self.assertEqual(context['cooperative_arrivals'],{'b'})
            self.assertEqual(joint.node.c['required_robot_count'],3)
            u._cancel.assert_not_called()
            self.assertEqual(u.instruction_revision,2)

    def test_started_cooperative_target_waits_for_new_prerequisite(self):
        # Sim 2026-12-16 round 5: target 1 (already started) gained requires_success
        # target 3, yet robot1/robot4 were dispatched to it immediately.
        with tempfile.TemporaryDirectory() as directory:
            u=object.__new__(MixedRescueUnits)
            u.directory=Path(directory);u.instruction_revision=4;u.robots=('robot1','robot4')
            spec=dict(id='target_1',target_id=1,kind='cooperative',operation='rescue',robots=[],
                      required_robots=['robot1','robot4'],requires_success=['target_3'])
            u.c=dict(instruction_tasks={'1':{}},instruction_options=dict(revision=4))
            u.pending={};u.held_assignments={};u.remaining={};u.completed={};u.skipped={}
            u.cooperative_ids=[];u.waiting_since={}
            u.children={r:NS(node=NS(c={})) for r in u.robots}
            joint=NS(node=NS(c={},targets={}),reset_dwell=Mock())
            context=dict(joint=joint,cooperative_id=1,cooperative_goals={'robot1':dict(target_id=1)},
                         cooperative_arrivals=set(),joint_started=True)
            u.cooperative_targets={1:context};u.event=Mock();u._cancel=Mock()
            u.start_cooperative_target=Mock()
            prepared=dict(instruction_tasks={'1':spec},required_targets=[dict(id=1,type='cooperative')],
                          instruction_registry=dict(targets=[]))
            (u.directory/'task2b-live-update.json').write_text(json.dumps(dict(revision=5,
                tasks=[spec],changed_target_ids=[1])))
            with patch('edgeai_tasks.live_instructions.prepare_instruction',return_value=prepared):
                u.apply_live_instruction()
            self.assertIsNone(context['cooperative_id'])
            self.assertEqual(context['cooperative_goals'],{})
            u.start_cooperative_target.assert_not_called()
            # Re-admitted to the normal gate, which opens only after target 3 succeeds.
            self.assertEqual(u.cooperative_ids,[1])
            self.assertFalse(u.target_ready(1))
            u.completed[3]=dict(success=True,target_id=3)
            self.assertTrue(u.target_ready(1))


if __name__=='__main__':unittest.main()
