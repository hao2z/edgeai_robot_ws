"""Camera freshness must reflect processed images, including marker-free ones."""
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from edgeai_autonomy.detector import Detector


class PerceptionStatusTests(unittest.TestCase):
    def node(self):
        return SimpleNamespace(
            info=object(), last_processed=-1., last_debug=100.,
            last_processed_image_stamp=None, processed_frames=0,
            seconds=Detector.seconds,
            detector=SimpleNamespace(detectMarkers=Mock(return_value=([], None, []))),
            status_publisher=Mock())

    def image(self, sec=1, nanosec=0, encoding='rgb8'):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
                               encoding=encoding, height=2, width=2, step=6, data=bytes(12))

    def test_blank_processed_frame_updates_freshness(self):
        node=self.node()
        Detector.on_image(node,self.image())
        self.assertEqual(node.processed_frames,1)
        self.assertEqual(node.last_processed_image_stamp,1.)
        Detector.publish_status(node)
        before=node.status_publisher.publish.call_args.args[0].data
        Detector.publish_status(node)
        self.assertEqual(node.status_publisher.publish.call_args.args[0].data,before)
        self.assertEqual(json.loads(before),{'last_processed_image_stamp':1.,'processed_frames':1})

    def test_skipped_frames_do_not_make_camera_fresh(self):
        node=self.node()
        node.info=None
        Detector.on_image(node,self.image())
        node.info=object()
        Detector.on_image(node,self.image(encoding='bgr8'))
        Detector.on_image(node,self.image(nanosec=100_000_000))
        self.assertIsNone(node.last_processed_image_stamp)
        self.assertEqual(node.processed_frames,0)
        node.detector.detectMarkers.assert_not_called()

    def test_processing_failure_does_not_update_freshness(self):
        node=self.node()
        node.detector.detectMarkers.side_effect=RuntimeError('processing failed')
        with self.assertRaises(RuntimeError):
            Detector.on_image(node,self.image())
        self.assertIsNone(node.last_processed_image_stamp)
        self.assertEqual(node.processed_frames,0)


if __name__=='__main__':
    unittest.main()
