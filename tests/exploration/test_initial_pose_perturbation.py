"""Bounded, replayable initial estimation errors without changing spawn poses."""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/edgeai_mission'))
from edgeai_runtime.mission_fleet import perturb_initial_priors


class InitialPosePerturbation(unittest.TestCase):
    def test_rooms_physical_starts_fit_actual_obstacles_and_failed_seed(self):
        import importlib.util
        import json
        import subprocess
        import tempfile
        import yaml
        tools=ROOT/'src/edgeai_simulation/tools'
        sys.path.insert(0,str(tools))
        from spawn_perturbation import perturb_spawns, polygon, overlaps
        from generate_navigation_truth_map import collision_boxes
        share=ROOT/'src/edgeai_simulation'
        spec=importlib.util.spec_from_file_location('rooms_simulation_support',share/'launch/simulation_support.py')
        support=importlib.util.module_from_spec(spec);spec.loader.exec_module(support)
        fleet=yaml.safe_load((ROOT/'config/arenas/robots_rooms.yaml').read_text())['robots']
        nav=yaml.safe_load((ROOT/'src/edgeai_navigation/config/nav2_common.yaml').read_text())
        footprint=json.loads(nav['local_costmap']['local_costmap']['ros__parameters']['footprint'])
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);gui=folder/'gui.config'
            gui.write_text('<plugin filename="MinimalScene"><camera_pose>0 0 8 0 1.57 1.57</camera_pose></plugin>')
            prepared=folder/'rooms.sdf'
            subprocess.run([sys.executable,str(tools/'prepare_observation_world.py'),
                str(share/'worlds/competition_rooms.sdf'),str(prepared),str(gui),
                '0 0 8 0 1.57 1.57',str(ROOT/'config/arenas/obstacles_rooms.yaml')],check=True)
            world=folder/'world.sdf'
            support.make_world(share,ROOT/'config/arenas/targets_rooms.yaml',world,prepared)
            obstacles=[polygon([(-b['size'][0]/2,-b['size'][1]/2),(b['size'][0]/2,-b['size'][1]/2),
                (b['size'][0]/2,b['size'][1]/2),(-b['size'][0]/2,b['size'][1]/2)],b['pose']) for b in collision_boxes(world)]
            for seed in (1457436088809165381,0,42):
                record=folder/'spawn.json'
                record.write_text(json.dumps(dict(reference='robot1',seed=seed,settings=dict(
                    enabled=True,translation_m=.1,yaw_deg=10.,translation_std_m=.05,yaw_std_deg=3.33,max_attempts=100))))
                bodies=[]
                for robot in perturb_spawns(fleet,world,record,footprint):
                    body=polygon(footprint,[*robot['pose'][:2],robot['pose'][5]])
                    self.assertFalse(any(overlaps(body,other) for other in obstacles+bodies),robot['name'])
                    bodies.append(body)

    def test_bounded_replayable_errors_preserve_reference_and_inputs(self):
        priors = {'robot1': [0., 0., 0.], 'robot2': [1., .5, 3.1],
                  'robot3': [-1., 0., 0.], 'robot4': [.5, 1., -.1]}
        settings = dict(enabled=True, translation_m=.2, yaw_deg=10., translation_std_m=.07, yaw_std_deg=3.33, seed=42)
        estimated, record = perturb_initial_priors(priors, 'robot1', settings)
        self.assertEqual((estimated, record), perturb_initial_priors(priors, 'robot1', settings))
        self.assertEqual(estimated['robot1'], priors['robot1'])
        self.assertEqual(priors['robot2'], [1., .5, 3.1])
        for robot in ('robot2', 'robot3', 'robot4'):
            dx, dy, yaw = record['robots'][robot]['error']
            self.assertTrue(0 <= math.hypot(dx, dy) <= .2)
            self.assertTrue(0 <= abs(yaw) <= math.radians(10))
            self.assertTrue(-math.pi <= estimated[robot][2] <= math.pi)

    def test_generated_seed_replays_and_disabled_is_identity(self):
        priors = {'robot1': [0., 0., 0.], 'robot2': [1., 0., 0.]}
        estimated, record = perturb_initial_priors(priors, 'robot1', dict(enabled=True))
        replay, _ = perturb_initial_priors(priors, 'robot1', dict(enabled=True, seed=record['seed']))
        self.assertEqual(estimated, replay)
        self.assertEqual(perturb_initial_priors(priors, 'robot1', dict(enabled=False))[0], priors)

    def test_invalid_settings_rejected(self):
        for settings in (dict(translation_m=-1), dict(yaw_deg=float('nan')),
                         dict(translation_std_m=-.1), dict(yaw_std_deg=0), dict(seed='42')):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                perturb_initial_priors({'robot1': [0., 0., 0.]}, 'robot1', settings)


if __name__ == '__main__':
    unittest.main()
