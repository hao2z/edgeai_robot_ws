"""Offline swept-body safety tests; no ROS graph or simulation is launched."""
import json
from pathlib import Path
import unittest
import numpy as np
from edgeai_autonomy.motion_safety import swept_check, escape_command, limited_command, clearance


class MotionSafetyTests(unittest.TestCase):
    def test_speed_reduction_preserves_direction_and_still_checks_swept_body(self):
        command,check=limited_command([[.32,0.]],.15,0.)
        self.assertTrue(check['safe'])
        self.assertGreater(command[0],0.)
        self.assertLess(command[0],.15)
        self.assertEqual(command[1],0.)
        self.assertTrue(swept_check([[.32,0.]],*command)['safe'])
        self.assertEqual(limited_command([[0.,0.]],.15,0.)[0],[0.,0.])

    def test_bashful_uses_body_edge_instead_of_circumscribed_radius(self):
        shape = (.20, .08, .17, .09)
        side = [[0., .28]]
        self.assertAlmostEqual(clearance(side, radius=.39, footprint=shape)[0], .02)
        self.assertTrue(swept_check(side, .05, 0., radius=.39, footprint=shape)['safe'])
        self.assertFalse(swept_check([[0., .25]], .05, 0., radius=.39, footprint=shape)['safe'])
        self.assertFalse(swept_check([[.32, 0.]], .06, 0., radius=.39, footprint=shape)['safe'])

    def test_corner_margin_is_euclidean_not_double_axis_padding(self):
        self.assertAlmostEqual(float(clearance([[.235,.19]])[0]),np.hypot(.02,.02)-.025)

    def test_saved_robot2_scan_allows_safe_turn_and_forward_departure(self):
        root=Path(__file__).resolve().parents[1]/'artifacts/midterm_20261112_072537/part2/diagnostics'
        if not root.exists():self.skipTest('Local recorded run is not tracked')
        for snapshot in sorted(root.glob('snapshot_*navigation_failed')):
            metadata=json.loads((snapshot/'snapshot.json').read_text())['scans']['/robot2/scan']
            r=np.load(snapshot/metadata['file'])['ranges']
            a=metadata['angle_min']+np.arange(len(r))*metadata['angle_increment']
            good=np.isfinite(r)&(r>=metadata['range_min'])
            points=np.c_[r[good]*np.cos(a[good])+.10,r[good]*np.sin(a[good])+.08]
            self.assertGreater(float(clearance(points).min()+.025),.04)
            self.assertTrue(swept_check(points,0.,.35)['safe'])
            self.assertTrue(swept_check(points,.05,0.)['safe'])
    def test_shallow_corner_allows_escape_but_not_inward_rotation(self):
        points = [[-.23145, -.194]]
        self.assertFalse(swept_check(points, 0., .06)['safe'])
        self.assertTrue(swept_check(points, .05, 0.)['safe'])
        self.assertFalse(swept_check(points, -.05, 0.)['safe'])
        self.assertEqual(escape_command(points), [.05, 0.])

    def test_swept_path_checks_obstacle_outside_current_rectangle(self):
        self.assertFalse(swept_check([[.36, 0.]], .15, 0.)['safe'])
        self.assertTrue(swept_check([[.36, 0.]], -.05, 0.)['safe'])
        # The rear swings about the offset drive axle, not the chassis origin.
        self.assertFalse(swept_check([[-.23, -.205]], 0., .35)['safe'])

    def test_deep_intrusion_and_new_obstacle_are_never_escaped_through(self):
        self.assertIsNone(escape_command([[0., 0.]]))
        self.assertFalse(swept_check([[float('nan'), 0.]], .05, 0.)['safe'])
        self.assertFalse(swept_check([[.5, 0.]], float('nan'), 0.)['safe'])
        # Moving away from one corner must not enter an obstacle in front.
        points = [[-.23145, -.194], [.27, 0.]]
        self.assertIsNone(escape_command(points))

    def test_saved_full_scan_reproduces_stall_and_safe_escape(self):
        root = Path(__file__).resolve().parents[1]
        snapshot = root/'artifacts/midterm_20261112_025500/part1/diagnostics/snapshot_002_navigation_failed'
        if not snapshot.exists():
            self.skipTest('Local recorded run is not tracked in Git')
        metadata = json.loads((snapshot/'snapshot.json').read_text())['scans']['/scan']
        r = np.load(snapshot/metadata['file'])['ranges']
        angles = metadata['angle_min']+np.arange(len(r))*metadata['angle_increment']
        valid = np.isfinite(r) & (r >= metadata['range_min'])
        points = np.c_[r[valid]*np.cos(angles[valid])+.10, r[valid]*np.sin(angles[valid])+.08]
        # This historical point was inside the oversized old margin, not the body.
        self.assertTrue(swept_check(points, 0., .06)['safe'])
        self.assertEqual(escape_command(points), [.05, 0.])
        # Frozen-world replay of a 10 cm forward escape, rechecking every 2 mm.
        for distance in np.arange(0., .10, .002):
            self.assertTrue(swept_check(points-[distance, 0.], .05, 0.)['safe'])


if __name__ == '__main__':
    unittest.main()
