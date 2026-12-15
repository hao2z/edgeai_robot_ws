"""Compass conversion, instruction resource checks and map legality."""
import json
import io
import importlib.util
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from PIL import Image

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_mission/scripts')]
from prepare_mission import load_task2b_plan
from edgeai_tasks.instruction_plan import prepare_instruction


class InstructionPlan(unittest.TestCase):
    def setUp(self):
        self.temporary=tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory=Path(self.temporary.name)
        self.manifest=[dict(id=1,type='single'),dict(id=10,type='cooperative')]
        self.config=dict(directory=str(self.directory),required_targets=self.manifest,
                         cooperative=True,
                         fleet=dict(localization_robots=['robot1','robot2','robot3','robot4'],
                            task_robots=dict(single_rescue=['robot1','robot2','robot3'],
                                            cooperative_rescue=['robot1','robot2','robot3'])))
        (self.directory/'cooperative-targets.json').write_text(json.dumps(dict(frame_id='map',
            targets=[dict(id=1,type='single',x=.5,y=.5,yaw=0.)])))
        (self.directory/'mission-reference.json').write_text(json.dumps(dict(mapping_start_pose=[1.,1.,math.pi/2])))
        Image.new('L',(30,30),255).save(self.directory/'map.pgm')
        (self.directory/'cooperative-map.yaml').write_text('image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\nfree_thresh: 0.196\n')

    def compile(self, rows):
        path=self.directory/'plan.json'
        path.write_text(json.dumps(dict(tasks=rows)))
        return load_task2b_plan(path,self.manifest,self.config['fleet']['localization_robots'])

    def test_scoped_command_validation_and_empty_command_is_noop(self):
        spec=importlib.util.spec_from_file_location('scoped_console',ROOT/'scripts/llm/task2b-console.py')
        console=importlib.util.module_from_spec(spec);spec.loader.exec_module(console)
        candidate=self.directory/'task2b-plan-candidate.json'
        candidate.write_text(json.dumps(dict(action='cancel_robot',cancel_robots=['robot2'],tasks=[])))
        self.assertEqual(load_task2b_plan(candidate,self.manifest,self.config['fleet']['localization_robots']),[])
        for command in (dict(action='cancel_robot',tasks=[]),
                        dict(action='cancel_robot',cancel_robots=['robot9'],tasks=[]),
                        dict(action='assign',tasks=[])):
            candidate.write_text(json.dumps(command))
            with self.assertRaises(ValueError):
                load_task2b_plan(candidate,self.manifest,self.config['fleet']['localization_robots'])
        candidate.write_text('{"tasks":[]}')
        saved=self.directory/'task2b-active-plan.json'
        saved.write_text('{"round":4,"tasks":[],"states":{}}')
        before=saved.read_bytes()
        self.assertEqual(console.validate_plan(candidate,self.config,self.manifest),[])
        self.assertTrue(json.loads((self.directory/'task2b-update.json').read_text())['no_op'])
        self.assertEqual(saved.read_bytes(),before)

    def test_reinforce_completed_virtual_target_keeps_location_and_original_robot(self):
        spec=importlib.util.spec_from_file_location('virtual_console',ROOT/'scripts/llm/task2b-console.py')
        console=importlib.util.module_from_spec(spec);spec.loader.exec_module(console)
        previous=self.compile([dict(target_id=100000,location=dict(x=.5,y=.5),
            required_robots=['robot4'],requires_success=[])])
        (self.directory/'task2b-active-plan.json').write_text(json.dumps(dict(
            tasks=previous,states={'target_100000':'succeeded'})))
        candidate=self.directory/'candidate.json'
        candidate.write_text(json.dumps(dict(action='append',tasks=[dict(target_id=100000,
            update='reinforce',additional_robots=1,required_robots=['robot3'],requires_success=[])])))
        tasks=console.validate_plan(candidate,self.config,self.manifest)
        self.assertEqual(tasks[0]['location'],dict(x=.5,y=.5))
        self.assertEqual(tasks[0]['robot_count'],2)
        self.assertEqual(tasks[0]['required_robots'],['robot4','robot3'])
        candidate.write_text(json.dumps(dict(tasks=[dict(target_id=100009,
            update='reinforce',required_robots=['robot3'],requires_success=[])])))
        with self.assertRaises(ValueError):console.validate_plan(candidate,self.config,self.manifest)

    def test_explicit_robot_scope_and_relative_virtual_navigation(self):
        tasks=self.compile([dict(target_id=100000,operation='navigate',robots=['robot2'],
            location=dict(relative_to=1,east_m=.2,north_m=.3),requires_success=[])])
        result=prepare_instruction(self.config,tasks)
        goal=result['instruction_tasks']['100000']['map_goal']
        self.assertAlmostEqual(goal['x'],.7)
        self.assertAlmostEqual(goal['y'],.8)
        self.assertEqual(result['instruction_tasks']['100000']['robots'],['robot2'])
        self.assertNotIn('map_goal',tasks[0])

    def test_rotated_start_defines_east_independently_of_marker_normal(self):
        (self.directory/'mission-reference.json').write_text(json.dumps(dict(mapping_start_pose=[1.,1.,0.])))
        tasks=self.compile([dict(target_id=100000,operation='navigate',
            location=dict(relative_to=1,east_m=.2,north_m=0.),requires_success=[])])
        goal=prepare_instruction(self.config,tasks)['instruction_tasks']['100000']['map_goal']
        self.assertAlmostEqual(goal['x'],.5)
        self.assertAlmostEqual(goal['y'],.3)

    def test_default_robot_scope_and_dependency_preserved(self):
        tasks=self.compile([dict(target_id=1,requires_success=[]),dict(target_id=10,requires_success=[1])])
        self.assertEqual(tasks[0]['robots'],[])
        self.assertEqual(tasks[1]['requires_success'],['target_1'])

    def test_standby_assignment_expands_dispatch_scope_without_changing_project_defaults(self):
        tasks=self.compile([dict(target_id=1,robots=['robot4'],requires_success=[])])
        result=prepare_instruction(self.config,tasks)
        self.assertIn('robot4',result['fleet']['task_robots']['single_rescue'])
        self.assertNotIn('robot4',self.config['fleet']['task_robots']['single_rescue'])

    def test_activation_only_plan_needs_no_fake_target_and_validates_names(self):
        path=self.directory/'enable.json'
        path.write_text(json.dumps(dict(tasks=[],enable_robots=['robot4'])))
        self.assertEqual(load_task2b_plan(path,self.manifest,self.config['fleet']['localization_robots']),[])
        path.write_text(json.dumps(dict(tasks=[],enable_robots=['robot9'])))
        with self.assertRaises(ValueError):
            load_task2b_plan(path,self.manifest,self.config['fleet']['localization_robots'])

    def test_disable_only_and_conflicting_membership_requests(self):
        path=self.directory/'disable.json'
        path.write_text(json.dumps(dict(tasks=[],disable_robots=['robot2'])))
        self.assertEqual(load_task2b_plan(path,self.manifest,self.config['fleet']['localization_robots']),[])
        for plan in (dict(tasks=[],disable_robots=['robot2'],enable_robots=['robot2']),
                     dict(tasks=[dict(target_id=1,robots=['robot2'],requires_success=[])],disable_robots=['robot2'])):
            path.write_text(json.dumps(plan))
            with self.assertRaises(ValueError):load_task2b_plan(path,self.manifest,self.config['fleet']['localization_robots'])

    def test_unknown_robots_and_insufficient_cooperative_scope_rejected(self):
        for robots in (['robot9'],['robot1']):
            with self.assertRaises(ValueError):
                self.compile([dict(target_id=10,robots=robots,requires_success=[])])

    def test_occupied_unknown_and_outside_virtual_targets_rejected(self):
        for shade,position in ((0,.5),(205,.5),(255,5.)):
            Image.new('L',(30,30),shade).save(self.directory/'map.pgm')
            tasks=self.compile([dict(target_id=100000,location=dict(x=position,y=position),requires_success=[])])
            with self.assertRaises(ValueError):prepare_instruction(self.config,tasks)

    def test_invalid_coordinates_and_virtual_ids_rejected(self):
        for target,x in ((1,.5),(100000,float('nan'))):
            with self.assertRaises(ValueError):
                self.compile([dict(target_id=target,location=dict(x=x,y=0.),requires_success=[])])

    def test_console_sends_fleet_prompt_schema_and_records_stream(self):
        spec=importlib.util.spec_from_file_location('instruction_console',ROOT/'scripts/llm/task2b-console.py')
        console=importlib.util.module_from_spec(spec);spec.loader.exec_module(console)
        reply={'tasks':[dict(target_id=1,robots=['robot2'],requires_success=[])]}
        chunk={'choices':[{'delta':{'reasoning_content':'Use the assigned robot.',
                                    'content':json.dumps(reply)},'finish_reason':'stop'}]}
        opener=Mock()
        opener.open.return_value=io.BytesIO(('data: '+json.dumps(chunk)+'\n\ndata: [DONE]\n').encode())
        record={}
        with patch.object(console.urllib.request,'build_opener',return_value=opener):
            returned=console.resolve_plan('http://127.0.0.1:18080','Robot 2 rescues T1.',
                self.manifest,{'1':'T1','10':'TC1'},robot_names=self.config['fleet']['localization_robots'],record=record)
        self.assertEqual(returned,reply)
        request=json.loads(opener.open.call_args.args[0].data)
        self.assertIn('robot1, robot2, robot3',request['messages'][0]['content'])
        self.assertIn('+X east',request['messages'][0]['content'])
        branches=request['response_format']['schema']['properties']['tasks']['items']['oneOf']
        self.assertTrue(any('location' in branch['required'] for branch in branches))
        self.assertEqual(request['chat_template_kwargs'], {'enable_thinking': False})
        self.assertEqual(record['request'],request)
        self.assertEqual(record['finish_reason'],'stop')

    def test_navigation_schema_requires_coordinates_or_known_target(self):
        from jsonschema import Draft202012Validator
        spec=importlib.util.spec_from_file_location('navigation_schema_console',ROOT/'scripts/llm/task2b-console.py')
        console=importlib.util.module_from_spec(spec);spec.loader.exec_module(console)
        request=json.loads((ROOT/'scripts/llm/task2b-example-request.json').read_text())
        console.constrain_navigation_schema(request,self.manifest,
            dict(active_plan=dict(tasks=[dict(target_id=100001)])))
        validator=Draft202012Validator(request['response_format']['schema'])
        def row(**fields):return dict(target_id=100000,requires_success=[],operation='navigate',**fields)
        valid=[row(location=dict(x=1.,y=0.)),
               row(location=dict(relative_to=1,east_m=1.,north_m=0.)),
               dict(target_id=1,requires_success=[],operation='navigate'),
               dict(target_id=100001,requires_success=[],operation='navigate'),
               dict(target_id=1,requires_success=[])]
        invalid=[row(),row(location=dict(x=1.)),row(location=dict(y=0.)),
                 row(location=dict(relative_to=1,east_m=1.)),
                 row(location=dict(x=1.,y=0.),dwell_s=0.),
                 row(location=dict(x=1.,y=0.),radius_m=0.)]
        for task in valid:
            task.setdefault('required_robots', [])
            task.setdefault('robot_count', 1)
            with self.subTest(task=task):self.assertTrue(validator.is_valid(dict(tasks=[task])))
        for task in invalid:
            with self.subTest(task=task):self.assertFalse(validator.is_valid(dict(tasks=[task])))

    def test_named_robot_schema_requires_total_or_reinforcement_increment(self):
        from jsonschema import Draft202012Validator
        schema=json.loads((ROOT/'scripts/llm/task2b-example-request.json').read_text())['response_format']['schema']
        validator=Draft202012Validator(schema)
        base=dict(target_id=10,requires_success=[],required_robots=['robot4'])
        valid=[dict(base,robot_count=1),dict(base,robot_count=2),
               dict(base,operation='navigate',robot_count=1,location=dict(x=1.,y=0.)),
               dict(base,operation='navigate',robot_count=1),
               dict(base,update='reinforce',additional_robots=1),
               dict(base,update='reinforce',robot_count=3),
               dict(target_id=10,requires_success=[],update='reinforce',required_robots=[],additional_robots=1),
               dict(target_id=10,requires_success=[],required_robots=[],robot_count=2)]
        invalid=[base,dict(target_id=10,requires_success=[],required_robots=[]),dict(base,operation='navigate'),
                 dict(base,operation='navigate',location=dict(x=1.,y=0.)),
                 dict(base,robot_count=0),dict(base,additional_robots=1),
                 dict(base,update='reinforce'),
                 dict(base,update='reinforce',robot_count=3,additional_robots=1)]
        for task in valid:
            with self.subTest(task=task):self.assertTrue(validator.is_valid(dict(tasks=[task])))
        for task in invalid:
            with self.subTest(task=task):self.assertFalse(validator.is_valid(dict(tasks=[task])))
        compiled=self.compile([dict(base,robot_count=1)])
        self.assertEqual(compiled[0]['kind'],'single')

    def test_cancel_only_and_unrepresentable_instructions(self):
        self.assertEqual(self.compile([]),[])
        path=self.directory/'unsupported.json'
        path.write_text(json.dumps(dict(tasks=[],error='Unsupported group completion criteria')))
        with self.assertRaisesRegex(ValueError,'completion criteria'):
            load_task2b_plan(path,self.manifest)

    def test_llm_rescue_type_overrides_fixed_target_type(self):
        registry=json.loads((self.directory/'cooperative-targets.json').read_text())
        registry['targets'].append(dict(id=10,type='cooperative',x=2.,y=2.,yaw=0.))
        (self.directory/'cooperative-targets.json').write_text(json.dumps(registry))
        tasks=self.compile([dict(target_id=1,rescue_type='cooperative',requires_success=[]),
                            dict(target_id=10,rescue_type='single',requires_success=[])])
        config=dict(self.config,cooperative=False)
        result=prepare_instruction(config,tasks)
        self.assertTrue(result['cooperative'])
        kinds={t['id']:t['type'] for t in result['instruction_registry']['targets']}
        self.assertEqual(kinds[1],'cooperative')
        self.assertEqual(kinds[10],'single')


class Task2BPlanValidation(unittest.TestCase):
    def test_prompt_examples_are_accepted_by_the_actual_plan_interface(self):
        import yaml
        catalogue=yaml.safe_load((ROOT/'src/edgeai_mission/config/competition_targets.yaml').read_text())['targets']
        examples=[json.loads(line) for line in (ROOT/'scripts/llm/task2b-prompt.txt').read_text().splitlines()
                  if line.startswith('{"')]
        self.assertTrue(examples)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'example.json'
            for index,example in enumerate(examples):
                with self.subTest(example=index):
                    path.write_text(json.dumps(example))
                    # Reinforcement examples state their context: that virtual task is active.
                    existing=[dict(id=t['target_id'],type='single') for t in example['tasks']
                              if t.get('update')=='reinforce' and t['target_id']>=100000]
                    load_task2b_plan(path,catalogue,['robot1','robot2','robot3','robot4'],dependency_targets=[1],
                                     existing_targets=existing)

    def load(self, rows, *, dependency_targets=(), **envelope):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'plan.json'
            path.write_text(json.dumps(dict(tasks=rows, **envelope)), encoding='utf-8')
            return load_task2b_plan(
                path, [dict(id=1, type='single'), dict(id=10, type='cooperative')],
                ['robot1', 'robot2', 'robot3'], dependency_targets=dependency_targets,
            )

    def test_assign_count_kind_and_completion_overrides(self):
        first, second = self.load([
            dict(target_id=1, requires_success=[], robot_count=3,
                 required_robots=['robot2'], radius_m=0.8, dwell_s=12),
            dict(target_id=10, requires_success=[1], robot_count=1),
        ])
        self.assertEqual(first, dict(id='target_1', target_id=1, update='assign',
            kind='cooperative', operation='rescue', robots=[], requires_success=[],
            robot_count=3, required_robots=['robot2'], radius_m=0.8, dwell_s=12))
        self.assertEqual(second['kind'], 'single')
        self.assertEqual(second['requires_success'], ['target_1'])
        self.assertNotIn('required_robots', second)

    def test_reinforce_preserves_omissions_and_defers_required_count(self):
        row = dict(target_id=10, requires_success=[], update='reinforce')
        self.assertEqual(self.load([row]), [dict(row, id='target_10')])
        required = ['robot1', 'robot2', 'robot3']
        task, = self.load([dict(row, additional_robots=1, required_robots=required)])
        self.assertEqual(task['required_robots'], required)
        self.assertEqual(task['additional_robots'], 1)
        self.assertNotIn('kind', task)
        task, = self.load([dict(row, robot_count=3)])
        self.assertEqual(task['kind'], 'cooperative')

    def test_envelope_and_external_dependencies(self):
        self.assertEqual(self.load([], mode='replace', cancel_targets=[10]), [])
        row = dict(target_id=1, requires_success=[42])
        task, = self.load([row], dependency_targets=[42])
        self.assertEqual(task['requires_success'], ['target_42'])
        with self.assertRaisesRegex(ValueError, 'unknown prerequisites'):
            self.load([row])
        with self.assertRaisesRegex(ValueError, 'dependency cycle'):
            self.load([dict(row, requires_success=[10]), dict(target_id=10, requires_success=[1])],
                      dependency_targets=[1, 10])
        for envelope in (dict(mode='append'), dict(cancel_targets=[True]), dict(cancel_targets='10')):
            with self.subTest(envelope=envelope), self.assertRaises(ValueError):
                self.load([], **envelope)

    def test_invalid_constraints(self):
        for fields, message in (
            (dict(update='other'), 'update'),
            (dict(robot_count=True), 'positive integer'),
            (dict(robot_count=4), 'fleet size'),
            (dict(robot_count=3, robots=['robot1', 'robot2']), 'Insufficient'),
            (dict(required_robots=['robot1', 'robot2']), 'exceeds robot_count'),
            (dict(required_robots=['robot1', 'robot1']), 'unique'),
            (dict(required_robots=['robot4']), 'Unknown robot'),
            (dict(required_robots=['robot1'], robots=['robot2']), 'explicit robots'),
            (dict(radius_m=float('inf')), 'positive and finite'),
            (dict(dwell_s=0), 'positive and finite'),
            (dict(additional_robots=1), 'requires reinforce'),
            (dict(update='reinforce', additional_robots=0), 'positive integer'),
            (dict(update='reinforce', additional_robots=1, robot_count=2), 'without robot_count'),
            (dict(update='reinforce', operation='navigate'), 'requires a rescue target'),
            (dict(update='reinforce', location=dict(x=1, y=1)), 'without a location'),
        ):
            with self.subTest(fields=fields), self.assertRaisesRegex(ValueError, message):
                self.load([dict(target_id=1, requires_success=[], **fields)])
        with self.assertRaisesRegex(ValueError, 'disabled robot'):
            self.load([dict(target_id=1, requires_success=[], required_robots=['robot1'])],
                      disable_robots=['robot1'])


if __name__=='__main__':unittest.main()
