"""Check the localization gate without moving a robot."""
from math import cos, sin
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/edgeai_navigation/scripts'))
from amcl_correction_guard import CorrectionWindow


class CorrectionGuardTest(unittest.TestCase):
    def test_staircase_jump_is_rejected_until_correction_recovers(self):
        guard = CorrectionWindow(3., .25, .25, 5.)
        for stamp in range(6):
            self.assertTrue(guard.accept(stamp, (0.,0.,0.), (0.,0.)))
        self.assertTrue(guard.accept(5.5, (0.,0.,.10), (0.,0.)))
        self.assertTrue(guard.accept(6., (0.,0.,.20), (0.,0.)))
        self.assertFalse(guard.accept(6.5, (0.,0.,.30), (0.,0.)))
        self.assertFalse(guard.accept(20., (0.,0.,.60), (0.,0.)))
        self.assertTrue(guard.accept(20.5, (0.,0.,.10), (0.,0.)))
        guard.reset()
        self.assertTrue(guard.accept(21., (1.,1.,.8), (0.,0.)))

    def test_robot_motion_does_not_change_the_map_correction(self):
        guard = CorrectionWindow(3., .25, .25, 0.)
        self.assertTrue(guard.accept(1., (0.,0.,0.), (0.,0.)))
        self.assertTrue(guard.accept(2., (0.,0.,0.), (8.,0.)))
        # Small rotation around the robot looks like a larger translation at the odom origin.
        self.assertTrue(guard.accept(3., (8.*(1.-cos(.05)),-8.*sin(.05),.05), (8.,0.)))
        self.assertFalse(guard.accept(3.5, (.5,0.,0.), (8.,0.)))


if __name__ == '__main__':
    unittest.main()
