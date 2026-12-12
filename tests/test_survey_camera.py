"""A completed motion without processed camera frames is not a camera survey."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch
from edgeai_autonomy.mission import Mission


class SurveyCameraTests(TestCase):
    def state(self, fresh):
        grid=SimpleNamespace(data=[0], info=SimpleNamespace(height=1,width=1,resolution=1.,
            origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.))))
        node=SimpleNamespace(config={'observation_clearance_m':.45,'require_survey_camera_progress':True},
            grid=grid,position=lambda:(.5,.5,0.),now=lambda:20.,perception_status={'processed_frames':5},
            transition=Mock(),spin_action=object(),surveyed=[],surveyed_axle=[])
        def action(*args, **kwargs):
            node.perception_status={'processed_frames':100 if fresh else 5,
                                    'last_processed_image_stamp':20. if fresh else 1.}
            return True
        def wait(predicate, *args):
            if not predicate(): raise RuntimeError('Timed out: processed camera frames')
        node.action=action
        node.wait=wait
        return node

    @patch('edgeai_autonomy.mission.clearance_at',return_value=1.)
    def test_successful_spin_without_camera_does_not_count(self, _):
        node=self.state(False)
        with self.assertRaises(RuntimeError): Mission.scan(node,required=False)
        self.assertEqual(node.surveyed,[])
        self.assertEqual(node.surveyed_axle,[])

    @patch('edgeai_autonomy.mission.clearance_at',return_value=1.)
    def test_processed_frames_allow_scan_and_record_axle_center(self, _):
        node=self.state(True)
        self.assertTrue(Mission.scan(node,required=False))
        self.assertEqual(node.surveyed,[(.5,.5)])
        self.assertAlmostEqual(node.surveyed_axle[0][0],.5875)
