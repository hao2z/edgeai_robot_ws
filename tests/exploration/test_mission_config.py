"""Stage configuration derivation checks; no motion."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_navigation/scripts'),str(ROOT/'src/edgeai_mission/scripts')]
from prepare_mission import mission_targets, prepare
from navigation_config import load_navigation

MIDTERM_TARGETS = ROOT/'config/arenas/targets_midterm.yaml'


class MissionConfig(unittest.TestCase):
    def test_clock_selection_reaches_runtime_and_nested_nav_parameters(self):
        from edgeai_runtime.clock_config import configure_time, ros_time_argument, use_sim_time
        for simulated in (False, True):
            with self.subTest(simulated=simulated), tempfile.TemporaryDirectory() as temporary:
                d=Path(temporary)
                nav=load_navigation(ROOT/'src/edgeai_navigation/config','rpp')
                configure_time(nav,simulated)
                def check_blocks(value):
                    if isinstance(value,dict):
                        for key,child in value.items():
                            if key=='ros__parameters':self.assertIs(child['use_sim_time'],simulated)
                            else:check_blocks(child)
                check_blocks(nav)
                (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(nav))
                with patch.dict('os.environ',EDGEAI_USE_SIM_TIME=str(simulated).lower()):
                    config=prepare(ROOT,d,ROOT/'src/edgeai_mission/config/single_rescue.yaml',
                                   d/'map',600,True,'frontier',
                                   targets_file=ROOT/'config/arenas/targets_competition.yaml')
                self.assertIs(config['use_sim_time'],simulated)
                self.assertEqual(ros_time_argument(config),'use_sim_time:='+str(simulated).lower())
                self.assertEqual(config['unit_response_timeout_s'],10.)
                self.assertIn('task_timeout_s',config)
        with patch.dict('os.environ',EDGEAI_USE_SIM_TIME='false'):
            self.assertTrue(use_sim_time({'use_sim_time':True}))
        with self.assertRaises(ValueError):use_sim_time({'use_sim_time':'invalid'})

    def test_final_rule_maps_propagate_fast_dwell_and_optional_heading(self):
        for name in ('targets.yaml', 'targets_competition.yaml', 'targets_rooms.yaml', 'targets_obstacle_rooms.yaml'):
            with self.subTest(arena=name), tempfile.TemporaryDirectory() as temporary:
                d = Path(temporary)
                (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(
                    load_navigation(ROOT/'src/edgeai_navigation/config', 'rpp')))
                prepare(ROOT, d, ROOT/'src/edgeai_mission/config/single_rescue.yaml',
                        d/'map', 600, True, 'frontier',
                        targets_file=ROOT/'config/arenas'/name)
                single = yaml.safe_load((d/'rescue-config.yaml').read_text())
                joint = yaml.safe_load((d/'cooperative-rescue-config.yaml').read_text())
                self.assertEqual(single['target_radius_m'], .5)
                self.assertEqual(joint['radius_m'], .7)
                for config in (single, joint):
                    self.assertEqual(config['dwell_s'], 2.)
                    self.assertEqual(config['settle_margin_s'], 0.)
                    self.assertFalse(config['heading_required'])

    def test_explicit_mapping_and_search_membership_is_independent_of_rescue(self):
        arena = ROOT/'config/arenas'
        for mappers in (['robot2'], ['robot1','robot3'], ['robot1','robot2','robot3']):
            with self.subTest(mappers=mappers), tempfile.TemporaryDirectory() as temporary:
                d = Path(temporary)
                nav = load_navigation(ROOT/'src/edgeai_navigation/config', 'rpp')
                (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(nav))
                manifest=yaml.safe_load((arena/'robots_obstacle_rooms.yaml').read_text())
                manifest.update(robot_count=3,mapping_robots=mappers,search_robots=['robot3'],rescue_robots=['robot1','robot2'])
                robots_file=d/'robots.yaml';robots_file.write_text(yaml.safe_dump(manifest))
                config = prepare(ROOT, d, ROOT/'src/edgeai_mission/config/single_rescue.yaml',
                                 d/'map', 600, True, 'frontier',
                                 robots_file=robots_file, robot_count=3, targets_file=arena/'targets_obstacle_rooms.yaml')
                fleet = config['fleet']
                robots = ['robot1', 'robot2', 'robot3']
                self.assertEqual(config['joint_mapping'], len(mappers) > 1)
                self.assertEqual(fleet['mapping_robots'], mappers)
                self.assertEqual(fleet['localization_robots'], robots)
                self.assertEqual(fleet['task_robots'], dict(find_targets=['robot3'],single_rescue=['robot1','robot2'],cooperative_rescue=['robot1','robot2']))

    def test_simulation_arena_origin_anchors_the_official_frame(self):
        # Official 2x2 start layout in the competition world (inner corner -2.5,-2.5).
        grid=dict(robot1=(1.2,.4),robot2=(.4,.4),robot3=(.4,1.2),robot4=(1.2,1.2))
        for origin in (None,[-2.5,-2.5,0.]):
            with self.subTest(origin=origin), tempfile.TemporaryDirectory() as temporary:
                d=Path(temporary)
                (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(load_navigation(ROOT/'src/edgeai_navigation/config','rpp')))
                manifest=dict(robot_count=4,arena_frame='organizer',mapping_robots=['robot1'],search_robots=['robot1'],
                              rescue_robots=list(grid),min_known_area_m2=20.,
                              robots=[dict(name=n,pose=[x-2.5,y-2.5,.01,0,0,0.]) for n,(x,y) in grid.items()])
                if origin:manifest['arena_origin_world']=origin
                robots_file=d/'robots.yaml';robots_file.write_text(yaml.safe_dump(manifest))
                config=prepare(ROOT,d,ROOT/'src/edgeai_mission/config/single_rescue.yaml',d/'map',600,True,'frontier',
                               robots_file=robots_file,targets_file=ROOT/'config/arenas/targets_competition.yaml')
                if origin is None:
                    self.assertNotIn('arena_start_pose',config)
                else:
                    self.assertEqual([round(v,6) for v in config['arena_start_pose']],[1.2,.4,0.])

    def test_task2b_plan_rejects_cycles_and_unknown_targets(self):
        from prepare_mission import load_task2b_plan
        targets = [dict(id=1, type='single')]
        with tempfile.TemporaryDirectory() as temporary:
            plan = Path(temporary)/'plan.yaml'
            plan.write_text('tasks: [{target_id: 1, requires_success: [1]}]')
            with self.assertRaisesRegex(ValueError, 'dependency cycle'):
                load_task2b_plan(plan, targets)
            plan.write_text('tasks: [{target_id: 9, requires_success: []}]')
            with self.assertRaisesRegex(ValueError, 'not in selected arena'):
                load_task2b_plan(plan, targets)
            plan.write_text('tasks: [{target_id: 1, requires_success: [2]}]')
            with self.assertRaisesRegex(ValueError, 'unknown prerequisites'):
                load_task2b_plan(plan, targets)
            plan.write_text('tasks: [{target_id: 1, requires_success: []}, {target_id: 1, requires_success: []}]')
            with self.assertRaisesRegex(ValueError, 'Duplicate Task 2B target ID'):
                load_task2b_plan(plan, targets)
            plan.write_text('tasks: [{target_id: 1, requires_success: []}, {target_id: 2, requires_success: [1]}]')
            parsed=load_task2b_plan(plan, targets+[dict(id=2,type='single')])
            self.assertEqual(parsed[1]['requires_success'],[parsed[0]['id']])

    def test_arena_rules_override_both_rescue_profiles(self):
        with tempfile.TemporaryDirectory() as temporary:
            d = Path(temporary)
            nav_dir = ROOT/'src/edgeai_navigation/config'
            (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(load_navigation(nav_dir, 'rpp')))
            arena = yaml.safe_load((ROOT/'config/arenas/targets_competition.yaml').read_text())
            arena['rescue_rules']['single'].update(normal_offset_m=.7, target_radius_m=.8)
            arena['rescue_rules']['cooperative'].update(radius_m=.8, dwell_s=7.)
            targets = d/'targets-config.yaml'
            targets.write_text(yaml.safe_dump(arena))
            plan = ROOT/'src/edgeai_mission/config/task2b/competition_dependencies.yaml'
            config = prepare(ROOT, d, ROOT/'src/edgeai_mission/config/single_rescue_midterm.yaml', d/'map', 600, True, 'frontier',
                             targets_file=targets, task2b_plan=plan)
            normal = yaml.safe_load((d/'rescue-config.yaml').read_text())
            joint = yaml.safe_load((d/'cooperative-rescue-config.yaml').read_text())
            self.assertEqual(config['target_count'], 4)
            self.assertEqual(normal['normal_offset_m'], .7)
            self.assertEqual(normal['target_radius_m'], .8)
            self.assertTrue(normal['alignment_enabled'])
            self.assertEqual((joint['target_id'], joint['radius_m'], joint['dwell_s']), (2, .8, 7.))
            self.assertEqual([task['target_id'] for task in config['task2b_plan']], [3,1,4,2])
            self.assertEqual((d/'task2b-plan.yaml').read_bytes(),plan.read_bytes())

    def test_competition_target_list_and_overrides(self):
        arena = ROOT/'config/arenas/targets_competition.yaml'
        expected = [dict(id=i, type='single') for i in (1, 3, 4)] + [dict(id=2, type='cooperative')]
        self.assertEqual(mission_targets(arena, True, count=4), expected)
        self.assertEqual(mission_targets(arena, True, '4:single,2:cooperative', 2), expected[2:])
        with self.assertRaisesRegex(ValueError, 'Expected 3 targets'):
            mission_targets(arena, True, count=3)
        self.assertEqual(mission_targets(arena, True, '1:cooperative,2:single'),
                         [dict(id=1,type='cooperative'),dict(id=2,type='single')])
        with self.assertRaisesRegex(ValueError, 'must be unique'):
            mission_targets(arena, True, '1:single,1:single,2:cooperative')

    def test_joint_mapping_uses_assigned_s1_tree_and_separate_policy_overrides(self):
        with tempfile.TemporaryDirectory() as temporary, patch.dict('os.environ',EDGEAI_JOINT_MAPPING='true'):
            d=Path(temporary)
            (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(load_navigation(ROOT/'src/edgeai_navigation/config','rpp')))
            config=prepare(ROOT,d,ROOT/'src/edgeai_mission/config/single_rescue_midterm.yaml',d/'map',600,True,'frontier',targets_file=MIDTERM_TARGETS)
            self.assertEqual(Path(config['task_trees']['single_rescue']).read_text(),
                             (ROOT/'src/edgeai_mission/config/tasks/fleet_rescue.xml').read_text())
            self.assertEqual(config['single_rescue_assignment']['max_navigation_attempts'],
                yaml.safe_load((ROOT/'src/edgeai_mission/config/rescue_dispatch.yaml').read_text())['max_navigation_attempts'])
            self.assertEqual(config['exploration_assignment']['max_navigation_attempts'],
                             yaml.safe_load((ROOT/'src/edgeai_mission/config/exploration.yaml').read_text())
                             ['max_navigation_attempts'])

    def test_search_and_scan_geometry_derived_from_runtime(self):
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary)
            nav=load_navigation(ROOT/'src/edgeai_navigation/config','rpp')
            (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(nav))
            c=prepare(ROOT,d,ROOT/'src/edgeai_mission/config/single_rescue_midterm.yaml',d/'map',600,True,'frontier',targets_file=MIDTERM_TARGETS)
            search=yaml.safe_load((d/'target-search-config.yaml').read_text())
            single=yaml.safe_load((d/'rescue-config.yaml').read_text())
            cooperative=yaml.safe_load((d/'cooperative-rescue-config.yaml').read_text())
            localization=yaml.safe_load((d/'fleet-localization-config.yaml').read_text())
            self.assertNotIn('search_timeout_s',single)
            self.assertNotIn('dwell_s',search)
            self.assertNotIn('min_scan_match_ratio',cooperative)
            self.assertNotIn('parking_radii_m',localization)
            self.assertEqual(c['task_timeout_s']['find_targets'],search['execution_timeout_s'])
            self.assertEqual(single['allowed_target_ids'], [1])
            self.assertNotIn('target_id', single)
            geometry=nav['local_costmap']['local_costmap']['ros__parameters']
            radius=max(math.hypot(x,y) for x,y in json.loads(geometry['footprint']))
            self.assertGreaterEqual(search['search_clearance_m'],radius+.05-1e-8)
            self.assertNotIn('initial_relative_pose',c)
            self.assertEqual(c['required_targets'],[dict(id=1,type='single'),dict(id=2,type='cooperative')])
            # 建图门槛由场地配置提供，其余建图参数来自公共mapping.yaml。
            mapping=dict(c['mapping']);mapping.pop('min_known_area_m2')
            self.assertEqual(mapping,yaml.safe_load((ROOT/'src/edgeai_mapping/config/mapping.yaml').read_text()))
            self.assertGreater(c['mapping']['min_known_area_m2'],0.)
            self.assertIn('find_targets',c['task_trees'])
            self.assertTrue(c['cooperative']);self.assertTrue(c['rescue_enabled'])
            self.assertEqual(c['fleet']['mapping_robots'],yaml.safe_load((ROOT/'config/arenas/robots_midterm.yaml').read_text())['mapping_robots'])
            self.assertEqual(c['fleet']['localization_robots'],['robot1','robot2','robot3','robot4'])
            self.assertEqual(c['fleet']['task_robots']['cooperative_rescue'],yaml.safe_load((ROOT/'config/arenas/robots_midterm.yaml').read_text())['rescue_robots'])
            cooperative_settings=yaml.safe_load((ROOT/'src/edgeai_mission/config/cooperative_rescue.yaml').read_text())
            self.assertEqual(c['task_attempts'],dict(explore=1,single_rescue=3,
                cooperative_rescue=cooperative_settings['rescue_repair_rounds']+1))
            self.assertEqual(c['task_navigation_attempts'],dict(explore=1,single_rescue=3,cooperative_rescue=3))
            self.assertEqual(c['task_timeout_s']['explore'],600.)
            self.assertIn('explore',c['task_trees'])
            self.assertEqual(c['exploration_assignment'],yaml.safe_load((ROOT/'src/edgeai_mission/config/exploration.yaml').read_text()) or {})
            for path in [c['tree'],*c['task_trees'].values()]:
                self.assertTrue(Path(path).is_relative_to(d))
                self.assertTrue(Path(path).is_file())
            disabled=prepare(ROOT,d,ROOT/'src/edgeai_mission/config/single_rescue_midterm.yaml',d/'map',600,True,'frontier',rescue_enabled=False,targets_file=MIDTERM_TARGETS)
            self.assertFalse(disabled['rescue_enabled'])


if __name__=='__main__':unittest.main()
