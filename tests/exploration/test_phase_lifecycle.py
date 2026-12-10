"""Task membership transitions and post-search export without remapping."""
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission/scripts'),str(ROOT/'src/edgeai_mission'),str(ROOT/'src/edgeai_navigation')]
from stage_manager import StageManager
from mission_stage import run

class PhaseLifecycle(unittest.TestCase):
    def manager(self,ready):
        n=object.__new__(StageManager)
        n.runtime=Mock();n.runtime.localization_state.return_value=dict(ready=ready)
        n.runtime.snapshot.return_value=dict(localization=dict(ready=ready))
        n.reference=None;n.shutting_down=threading.Event();n.publish=Mock()
        n.robots=Mock();n.reservation=threading.Lock();n.reservation.acquire()
        n.config=dict(fleet=dict(search_robots=['robot2'],rescue_robots=['robot1','robot3'],
                               localization_robots=['robot1','robot2','robot3']))
        return n

    def test_task_switch_uses_named_members_without_restarting_localization(self):
        for operation,enabled in [('activate_search',{'robot2'}),('activate_rescue',{'robot1','robot3'})]:
            n=self.manager(True)
            goal=NS(request=NS(operation=operation,timeout_sec=0.),is_cancel_requested=False,
                    publish_feedback=Mock(),succeed=Mock(),abort=Mock(),canceled=Mock())
            result=n.execute(goal)
            self.assertTrue(result.success,result.reason)
            self.assertEqual(n.robots.set_enabled.call_args_list,
                [unittest.mock.call(r,r in enabled) for r in n.config['fleet']['localization_robots']])
            n.runtime.execute.assert_not_called()
            self.assertFalse(n.reservation.locked())

    def test_unready_localization_prevents_dispatch_membership_switch(self):
        n=self.manager(False)
        goal=NS(request=NS(operation='activate_search',timeout_sec=0.),is_cancel_requested=False,
                publish_feedback=Mock(),succeed=Mock(),abort=Mock(),canceled=Mock())
        result=n.execute(goal)
        self.assertFalse(result.success)
        n.robots.set_enabled.assert_not_called()

    def test_search_exports_new_targets_without_changing_map(self):
        from PIL import Image
        with tempfile.TemporaryDirectory() as temporary:
            d=Path(temporary);Image.new('L',(4,4),255).save(d/'map.pgm')
            (d/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0,0,0]\n')
            before=(d/'map.pgm').read_bytes(),(d/'map.yaml').read_bytes()
            registry=dict(frame_id='map',map_binding=dict(finalized=True,mode='fixed_map'),
                          targets=[dict(id=11,type='cooperative',x=1.,y=2.,yaw=0.)])
            (d/'targets.json').write_text(json.dumps(registry))
            run('export_targets',dict(project_root=str(ROOT),directory=str(d),map_basename=str(d/'map')))
            self.assertEqual(json.loads((d/'cooperative-targets.json').read_text()),registry)
            self.assertEqual(json.loads((d/'handover-targets.json').read_text()),registry)
            self.assertEqual(before,((d/'map.pgm').read_bytes(),(d/'map.yaml').read_bytes()))
