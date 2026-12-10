"""Effective localization inputs and peer TF names; obstacle inputs stay raw."""
import json
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import yaml
from launch import LaunchContext

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_navigation/scripts'))
from fleet_config import namespaced_config
from navigation_config import load_navigation
spec=importlib.util.spec_from_file_location('cooperative_launch',ROOT/'src/edgeai_navigation/launch/fleet_localization.launch.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class LocalizationFilterLaunch(unittest.TestCase):
    def check(self,enabled,reuse=False,single=False,backend='amcl',simulated=True):
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary);(d/'robot2').mkdir();share=d/'share';(share/'config').mkdir(parents=True)
            (d/'mission-runtime.json').write_text(json.dumps(dict(use_sim_time=simulated)))
            filtering=yaml.safe_load((ROOT/'src/edgeai_navigation/config/fleet_scan_filter.yaml').read_text())
            filtering['localization']['enabled']=enabled
            (share/'config/fleet_scan_filter.yaml').write_text(yaml.safe_dump(filtering))
            (share/'config/amcl_correction_guard.yaml').write_text('enabled: false\n')
            (share/'config/slam_localization.yaml').write_text(
                (ROOT/'src/edgeai_mapping/config/slam_localization.yaml').read_text())
            (d/'slam-localization-seeds.json').write_text(json.dumps(
                dict(robot1=[0.,0.,0.],robot2=[0.,-.6,0.])))
            nav=load_navigation(ROOT/'src/edgeai_navigation/config','rpp')
            nav['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']=str(ROOT/'src/edgeai_navigation/config/behavior_trees/navigate_with_recovery.xml')
            originals=[]
            for ns in ('robot1','robot2'):
                folder=d if ns=='robot1' else d/ns;config=namespaced_config(nav,ns)
                text=yaml.safe_dump(config);originals.append(text);(folder/'nav2-runtime.yaml').write_text(text)
            context=LaunchContext();context.launch_configurations['directory']=str(d)
            context.launch_configurations['localization_backend']=backend
            localizer='slam_localization' if backend=='slam' else 'amcl'
            executable='fleet_slam_localizer' if backend=='slam' else 'amcl'
            pose_topic='localization_pose' if backend=='slam' else 'amcl_pose'
            context.launch_configurations['robots']='robot1' if single else 'robot1,robot2'
            context.launch_configurations['reused_navigation']='robot1,robot2' if reuse and not single else 'robot1'
            with patch.object(module,'get_package_share_directory',return_value=str(share)), \
                    patch.object(module,'IncludeLaunchDescription',wraps=module.IncludeLaunchDescription) as navigation, \
                    patch.object(module,'ExecuteProcess',wraps=module.ExecuteProcess) as processes, \
                    patch.object(module,'Node',wraps=module.Node) as nodes:
                actions=module.setup(context)
            self.assertEqual(navigation.call_count,0 if reuse or single else 1)
            authorities=[c for c in processes.call_args_list if any('navigation_authority.py' in str(a) for a in c.kwargs['cmd'])]
            self.assertEqual(len(authorities),0 if reuse or single else 1)
            self.assertEqual([c.kwargs['namespace'] for c in nodes.call_args_list
                if c.kwargs.get('executable')==executable],['robot1'] if single else ['robot1','robot2'])
            managers=[c.kwargs for c in nodes.call_args_list if c.kwargs.get('executable')=='lifecycle_manager']
            self.assertEqual(len(managers),2 if single else 3)
            self.assertEqual(managers[0]['parameters'][0]['node_names'],['map_server'])
            self.assertEqual(managers[1]['namespace'],'robot1')
            self.assertEqual(managers[1]['parameters'][0]['node_names'],[localizer])
            if not single:
                self.assertEqual(managers[2]['namespace'],'robot2')
                self.assertEqual(managers[2]['parameters'][0]['node_names'],[localizer])
            for i,ns in enumerate(('robot1',) if single else ('robot1','robot2')):
                folder=d if ns=='robot1' else d/ns
                filename='slam-localization.yaml' if backend=='slam' else 'amcl-localization.yaml'
                params=yaml.safe_load((folder/filename).read_text())['/**']['ros__parameters']
                self.assertIs(params['use_sim_time'],simulated)
                scan='scan_localization' if enabled and not single else 'scan'
                self.assertEqual(params['scan_topic'],f'/{ns}/{scan}' if backend=='slam' else scan)
                if backend=='slam':
                    self.assertEqual(params['map_name'],f'/{ns}/localization_grid')
                    self.assertFalse(params['do_loop_closing'])
                self.assertEqual((folder/'nav2-runtime.yaml').read_text(),originals[i])
                if enabled and not single:
                    params=yaml.safe_load((folder/'localization-scan-filter.yaml').read_text())['/**']['ros__parameters']
                    other='robot2' if ns=='robot1' else 'robot1'
                    self.assertEqual(params['own_odom_frame'],ns+'/odom')
                    self.assertEqual(params['other_base_frame'],other+'/base_footprint')
                    self.assertEqual(params['other_pose_topic'],'/'+other+'/'+pose_topic)
                    self.assertEqual(params['own_pose_topic'],pose_topic)
                    self.assertEqual(params['margin_m'],.05)
                else:self.assertFalse((folder/'localization-scan-filter.yaml').exists())

    def test_two_amcl_inputs_use_independent_peer_masks(self):self.check(True)

    def test_disabled_filters_restore_raw_amcl_inputs(self):self.check(False)

    def test_reuse_navigation_keeps_both_amcl_and_peer_masks(self):self.check(True,reuse=True)

    def test_reuse_navigation_without_localization_masks(self):self.check(False,reuse=True)

    def test_single_robot_launch_never_waits_for_robot2(self):self.check(True,single=True)

    def test_slam_uses_independent_maps_and_localization_peer_masks(self):
        self.check(True,reuse=True,backend='slam')

    def test_single_slam_has_no_peer_dependency(self):
        self.check(True,single=True,backend='slam')

    def test_real_clock_is_used_by_localization(self):
        for backend in ("amcl","slam"):
            with self.subTest(backend=backend):self.check(True,backend=backend,simulated=False)


if __name__=='__main__':unittest.main()
