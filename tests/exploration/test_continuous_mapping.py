"""Continuous SLAM readiness is separate from moving task membership."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace as NS

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_navigation')]
from edgeai_tasks.stage_runtime import StageRuntime
from edgeai_runtime.mission_fleet import fleet_layout,slam_robots


class ContinuousMapping(unittest.TestCase):
    def test_cooperative_quality_uses_live_slam_tf_without_second_localizer(self):
        from edgeai_mapping.localization_runtime import LocalizationRuntime
        from rclpy.time import Time
        node=NS(c=dict(continuous_mapping=True,max_data_age_s=.5,min_scan_match_ratio=.5),
                now=lambda:10.,buffer=Mock(),laser_match=Mock(return_value=.9))
        node.buffer.lookup_transform.return_value=NS(header=NS(stamp=Time(seconds=9.8).to_msg()))
        self.assertTrue(LocalizationRuntime.localized(node,'robot4',require_data=True))
        node.laser_match.return_value=.1
        with self.assertRaisesRegex(ValueError,'below threshold'):
            LocalizationRuntime.localized(node,'robot4',require_data=True)
        node.buffer.lookup_transform.return_value.header.stamp=Time(seconds=8.).to_msg()
        with self.assertRaisesRegex(ValueError,'transform stale'):
            LocalizationRuntime.localized(node,'robot4',require_data=True)

    def test_map_snapshot_does_not_finalize_live_target_anchors(self):
        sys.path.insert(0,str(ROOT/'src/edgeai_mission/scripts'))
        import mission_stage
        with tempfile.TemporaryDirectory() as directory:
            config=dict(project_root=str(ROOT),directory=directory,map_basename=directory+'/map',
                        joint_mapping=True,mapping=dict(continuous=True),use_sim_time=True)
            with patch.object(mission_stage,'finalize_joint_map') as freeze,patch.object(
                    mission_stage.subprocess,'run') as save,patch('export_handover.export') as export:
                mission_stage.run('save_map',config)
                freeze.assert_not_called()
                save.assert_called_once()
                export.assert_called_once()

    def test_all_slammers_but_only_selected_explorers(self):
        fleet=fleet_layout(True,{f'robot{i}':[0.,i*.6,0.] for i in range(1,5)},['robot1','robot2'])
        config=dict(fleet=fleet,mapping=dict(continuous=True))
        self.assertEqual(slam_robots(config),list(fleet['robots']))
        self.assertEqual(fleet['mapping_robots'],['robot1','robot2'])
        config['mapping']['continuous']=False
        self.assertEqual(slam_robots(config),['robot1','robot2'])

    def test_ready_requires_live_mapping_and_completed_barrier(self):
        with tempfile.TemporaryDirectory() as directory:
            fleet=fleet_layout(True,{'robot1':[0.,0.,0.],'robot2':[0.,.6,0.]},['robot1'])
            config=dict(directory=directory,fleet=fleet,mapping=dict(continuous=True))
            runtime=StageRuntime(config,Path(directory)/'mission-runtime.json')
            self.assertFalse(runtime.localization_state()['ready'])
            runtime.mapping=Mock();runtime.mapping.poll.return_value=None
            self.assertFalse(runtime.localization_state()['ready'])
            (Path(directory)/'ready').touch()
            result=runtime.execute('start_localization',lambda:False)
            self.assertTrue(result['ready'])
            self.assertEqual(result['backend'],'continuous_slam')
            self.assertIsNone(runtime.localizer)
            runtime.mapping.poll.return_value=1
            self.assertFalse(runtime.localization_state()['ready'])


if __name__=='__main__':unittest.main()
