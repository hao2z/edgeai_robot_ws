"""Task 2B grammar, repair, repeated visits, free-point snapping and the arena frame."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from jsonschema import Draft202012Validator
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'),
                str(ROOT/'src/edgeai_mapping'), str(ROOT/'src/edgeai_mission/scripts')]
from prepare_mission import load_task2b_plan  # noqa: E402
from edgeai_tasks.instruction_plan import prepare_instruction, validate_virtual_location  # noqa: E402

spec = importlib.util.spec_from_file_location('grammar_console', ROOT/'scripts/llm/task2b-console.py')
console = importlib.util.module_from_spec(spec)
spec.loader.exec_module(console)
ROBOTS = ['robot1', 'robot2', 'robot3', 'robot4']
MANIFEST = [dict(id=1, type='single'), dict(id=4, type='single'), dict(id=10, type='cooperative')]


def constrained(active=()):
    request = json.loads((ROOT/'scripts/llm/task2b-example-request.json').read_text())
    console.constrain_navigation_schema(request, MANIFEST,
        dict(active_plan=dict(tasks=[dict(target_id=t) for t in active])), ROBOTS)
    return request['response_format']['schema']


class Grammar(unittest.TestCase):
    def setUp(self):
        schema = constrained(active=[100001])
        self.validator = Draft202012Validator(schema)
        # The grammar follows only the anyOf alternatives (llama.cpp ignores the siblings).
        self.grammar = Draft202012Validator(dict(anyOf=schema['anyOf'], **{'$defs': schema['$defs']}))

    def ok(self, plan):
        return self.validator.is_valid(plan) and self.grammar.is_valid(plan)

    def test_observed_failures_are_unrepresentable(self):
        task = dict(target_id=4, requires_success=[], required_robots=['robot1'], robot_count=1)
        bad = {
            'garbage robot name': dict(action='cancel_target', cancel_robots=['],'], tasks=[]),
            'cancel_target without targets': dict(action='cancel_target', tasks=[]),
            'cancel fields mixed into assign': dict(action='assign', cancel_robots=['robot1'], tasks=[task]),
            'refusal with tasks': dict(tasks=[task], error='cannot do this part'),
            'virtual id without location': dict(tasks=[dict(task, target_id=100000)]),
            'catalogue id with location': dict(tasks=[dict(task, location=dict(x=1., y=0.))]),
            'relative to unknown target': dict(tasks=[dict(task, target_id=100002,
                                                          location=dict(relative_to=99, east_m=1., north_m=0.))]),
            'unknown robot': dict(tasks=[dict(task, required_robots=['robot9'])]),
            'runaway repetition': dict(tasks=[dict(task, target_id=100000+i, repeat_of=4) for i in range(20)]),
            'assign with no tasks': dict(action='assign', tasks=[]),
        }
        for name, plan in bad.items():
            with self.subTest(name):
                self.assertFalse(self.grammar.is_valid(plan))

    def test_intended_shapes_remain_representable(self):
        task = dict(target_id=4, requires_success=[], required_robots=['robot1'], robot_count=1)
        good = [
            dict(action='assign', tasks=[task]),
            dict(tasks=[task]),
            dict(tasks=[], error='target 9 is not in the catalogue'),
            dict(enable_robots=['robot4'], tasks=[]),
            dict(action='cancel_robot', cancel_robots=['robot1'], tasks=[]),
            dict(action='cancel_target', cancel_targets=[100001], tasks=[]),
            dict(action='replace_all', tasks=[]),
            dict(action='assign', tasks=[dict(task, target_id=100002, location=dict(x=1., y=2.))]),
            dict(action='assign', tasks=[task, dict(task, target_id=100003, repeat_of=4,
                                                    required_robots=['robot2'], requires_success=[4])]),
            dict(action='append', tasks=[dict(target_id=100001, update='reinforce', requires_success=[],
                                              required_robots=[], additional_robots=1)]),
        ]
        for plan in good:
            with self.subTest(plan=plan):
                self.assertTrue(self.ok(plan))

    def test_nonpositive_overrides_are_dropped_not_rejected(self):
        plan = dict(tasks=[dict(target_id=4, requires_success=[], radius_m=0, dwell_s=-1.)])
        notes = console.normalize_plan(plan)
        self.assertEqual(plan['tasks'][0], dict(target_id=4, requires_success=[]))
        self.assertEqual(len(notes), 2)


class Repair(unittest.TestCase):
    def test_one_repair_with_the_rejection_reason(self):
        bad = dict(tasks=[dict(target_id=4, requires_success=[]), dict(target_id=4, requires_success=[])])
        good = dict(tasks=[dict(target_id=4, requires_success=[])])
        calls = []

        def resolve(url, text, *args, record, turns, **kwargs):
            calls.append((text, list(turns)))
            plan = bad if len(calls) == 1 else good
            record['content'] = [json.dumps(plan)]
            return json.loads(json.dumps(plan))

        def validate(candidate, settings, targets):
            if len(json.loads(Path(candidate).read_text())['tasks']) > 1:
                raise ValueError('Duplicate Task 2B target ID: 4')
            return ['ok']
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(console, 'resolve_plan', resolve), patch.object(console, 'validate_plan', validate):
            record = {}
            plan, tasks = console.plan_instruction('u', 'robot4 rescues target 4 twice', MANIFEST, {}, {},
                                                   Path(directory)/'c.json', record=record, turns=iter([]))
        self.assertEqual((plan, tasks), (good, ['ok']))
        self.assertIn('Duplicate Task 2B target ID', calls[1][0])
        self.assertEqual(calls[1][1][0][0], 'robot4 rescues target 4 twice')
        self.assertIn('Duplicate', record['first_attempt']['error'])

    def test_refusals_and_unreachable_server_are_not_retried(self):
        def refuse(url, text, *args, record, **kwargs):
            record['content'] = ['{"tasks":[],"error":"target 9 is unknown"}']
            return dict(tasks=[], error='target 9 is unknown')

        def invalid(candidate, settings, targets):
            raise ValueError('Instruction cannot be executed: target 9 is unknown')
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(console, 'resolve_plan', Mock(side_effect=refuse)) as resolve, \
                patch.object(console, 'validate_plan', invalid):
            with self.assertRaisesRegex(ValueError, 'target 9'):
                console.plan_instruction('u', 'x', MANIFEST, {}, {}, Path(directory)/'c.json', record={})
            self.assertEqual(resolve.call_count, 1)

    def test_unknown_target_number_is_rejected_before_inference(self):
        # Observed on R1: "robot1 rescues target 9" became repeat_of 1, then invented coordinates.
        with patch.object(console, 'resolve_plan') as resolve:
            with self.assertRaisesRegex(ValueError, 'Target 9 is not'):
                console.plan_instruction('u', 'robot1 rescues target 9', MANIFEST, {}, {}, 'c.json', record={})
            with self.assertRaisesRegex(ValueError, 'Target 7 is not'):
                console.plan_instruction('u', '机器人2救援目标7', MANIFEST, {}, {}, 'c.json', record={})
            resolve.assert_not_called()

    def test_absolute_coordinates_must_have_been_stated(self):
        plan = dict(tasks=[dict(target_id=100000, location=dict(x=0.6, y=1.5))])
        with self.assertRaisesRegex(ValueError, 'not stated'):
            console.check_stated_coordinates(plan, ['robot1 rescues the victim'])
        console.check_stated_coordinates(plan, ['go to (0.6, 1.5)'])
        console.check_stated_coordinates(plan, ['send robot2 there too', 'robot1 to (0.6, -1.5)'])
        console.check_stated_coordinates(dict(tasks=[dict(target_id=100001, location=dict(
            relative_to=1, east_m=1.0, north_m=0.0))]), ['one metre east of S1'])

    def test_grammar_lets_assign_start_with_action(self):
        # Without an action-first assign shape, R1 answered every plan with replace_all.
        schema = constrained()
        starts = [alt for alt in schema['anyOf'] if alt['required'][:1] == ['action']]
        actions = {a for alt in starts for a in alt['properties']['action'].get('enum', [])} | {
            alt['properties']['action'].get('const') for alt in starts}
        self.assertTrue({'assign', 'append', 'replace_all'} <= actions)


class RepeatAndSnap(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.config = dict(directory=str(self.directory), required_targets=MANIFEST, cooperative=True,
                           fleet=dict(localization_robots=ROBOTS,
                                      task_robots=dict(single_rescue=ROBOTS, cooperative_rescue=ROBOTS)))
        (self.directory/'cooperative-targets.json').write_text(json.dumps(dict(frame_id='map', targets=[
            dict(id=1, type='single', x=.5, y=.5, yaw=0.), dict(id=4, type='single', x=1.5, y=.5, yaw=1.2)])))
        (self.directory/'mission-reference.json').write_text(json.dumps(dict(
            mapping_start_pose=[1., 1., math.pi/2], arena_in_map=[1., 1., 0.])))
        image = Image.new('L', (30, 30), 254)
        for col in range(10, 30):  # Occupied right half: x >= 1.0 m.
            for row in range(30):
                image.putpixel((col, row), 0)
        image.save(self.directory/'map.pgm')
        (self.directory/'cooperative-map.yaml').write_text(
            'image: map.pgm\nresolution: 0.1\norigin: [0,0,0]\nfree_thresh: 0.196\n')

    def compile(self, rows):
        path = self.directory/'plan.json'
        path.write_text(json.dumps(dict(tasks=rows)))
        return load_task2b_plan(path, MANIFEST, ROBOTS)

    def test_repeat_visit_clones_target_pose_with_own_identity(self):
        tasks = self.compile([dict(target_id=4, requires_success=[], required_robots=['robot4'], robot_count=1),
                              dict(target_id=100006, repeat_of=4, requires_success=[4],
                                   required_robots=['robot2'], robot_count=1)])
        self.assertEqual(tasks[1]['kind'], 'single')
        registry = {t['id']: t for t in prepare_instruction(self.config, tasks)['instruction_registry']['targets']}
        self.assertEqual((registry[100006]['x'], registry[100006]['yaw']), (1.5, 1.2))
        self.assertEqual(registry[100006]['repeat_of'], 4)
        for rows in ([dict(target_id=4, repeat_of=4, requires_success=[])],
                     [dict(target_id=100000, repeat_of=77, requires_success=[])],
                     [dict(target_id=100000, repeat_of=4, location=dict(x=0., y=0.), requires_success=[])]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                self.compile(rows)

    def test_blocked_virtual_point_moves_to_nearest_free_cell(self):
        x, y = validate_virtual_location(self.directory, 1.05, .5, .3)
        self.assertLess(x, 1.0)
        self.assertAlmostEqual(y, .55)
        self.assertLessEqual(math.dist((x, y), (1.05, .5)), .3)
        self.assertEqual(validate_virtual_location(self.directory, .5, .5, .3), (.5, .5))
        with self.assertRaisesRegex(ValueError, 'no free point'):
            validate_virtual_location(self.directory, 2.5, .5, .3)
        # Arena (0.05, -0.5) = map (1.05, 0.5); the operator sees where it went.
        tasks = self.compile([dict(target_id=100000, operation='navigate', location=dict(x=.05, y=-.5),
                                   requires_success=[], required_robots=[], robot_count=1)])
        adjusted = prepare_instruction(self.config, tasks)['instruction_tasks']['100000']['location_adjusted']
        self.assertLess(adjusted['x'], 0.)
        self.assertGreater(adjusted['moved_m'], 0.)


class ArenaFrame(unittest.TestCase):
    def test_planner_sees_robots_and_targets_in_the_arena_frame(self):
        arena = [2., 1., -math.pi/2]  # Primary started at map (2, 1) facing map +x.
        context = dict(arena_in_map=arena, targets={4: dict(x=2., y=0.)},
                       robots=dict(robot1=dict(pose=dict(status='available', x=3., y=1., yaw=0.))))
        result = console.allocation_context(context)
        robot = result['robots']['robot1']['position']
        # Map +x is arena +y (north) here: one metre along map x is one metre north.
        self.assertEqual((robot['frame'], robot['x'], robot['y'], robot['yaw']), ('arena', 0., 1., 1.57))
        self.assertEqual(result['targets']['4'], dict(frame='arena', x=1., y=0.))

    def test_without_reference_no_position_is_offered(self):
        context = dict(robots=dict(robot1=dict(pose=dict(status='available', x=3., y=1., yaw=0.))))
        self.assertIsNone(console.allocation_context(context)['robots']['robot1']['position'])

    def test_physical_primary_pose_anchors_the_official_arena(self):
        import yaml
        from scripts.deployment.physical_config import load
        scene = yaml.safe_load((ROOT/'config/arenas/real_test.yaml').read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'scene.yaml'
            scene['targets_file'] = str((ROOT/'config/arenas'/scene['targets_file']).resolve())
            # Any combination; omitted poses use the organizer starts (bashful R2, dopey R3).
            scene.update(mapping_robots=['robot1'], search_robots=['robot1'], rescue_robots=['robot1', 'robot3'],
                         robots=[{'name': 'robot1'}, {'name': 'robot3'}])
            path.write_text(yaml.safe_dump(scene))
            config = load(path, ROOT)
        self.assertEqual(config['arena_start_pose'], [1.2, 0.4, 0.0])
        relative = config['fleet']['robots']['robot3']['initial_relative_pose']
        self.assertEqual([round(v, 6) for v in relative], [-0.8, 0.8, 0.0])
        self.assertEqual(config['submission']['robot_ids']['robot1'], 'R2_bashful')
        self.assertEqual(config['submission']['targets']['5'], dict(target_id='C2', type='cooperative'))



if __name__ == '__main__':
    unittest.main()
