"""Prior-free global localization of one scan against a saved map."""
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/edgeai_mapping'))
from edgeai_mapping.global_localization import load_map, localize, scan_points  # noqa: E402

RES = .05


def room(asymmetric=True):
    """6 x 4 m walled room; an L-shaped wall breaks its 180 deg symmetry."""
    occupied = np.zeros((80, 120), bool)
    occupied[0, :] = occupied[-1, :] = occupied[:, 0] = occupied[:, -1] = True
    if asymmetric:
        occupied[20:50, 30:33] = True
        occupied[47:50, 33:75] = True
    return occupied, ~occupied, RES, [-1., -1., 0.]


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1], a[2]+b[2]]


def raycast(occupied, origin, pose, beams=360):
    ranges = []
    for angle in np.linspace(-math.pi, math.pi, beams, endpoint=False):
        r = 0.
        while True:
            r += RES/2
            x, y = pose[0]+r*math.cos(pose[2]+angle), pose[1]+r*math.sin(pose[2]+angle)
            col, row = int((x-origin[0])/RES), int((y-origin[1])/RES)
            if not (0 <= col < occupied.shape[1] and 0 <= row < occupied.shape[0]) or occupied[row, col]:
                break
        ranges.append(r)
    return np.array(ranges), -math.pi, 2*math.pi/beams


def angle_error(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


class GlobalLocalization(unittest.TestCase):
    def test_finds_base_pose_without_prior_from_noisy_partial_scan(self):
        occupied, free, res, origin = room()
        rng = np.random.default_rng(3)
        mount = [.05, 0., math.pi]  # laser 5 cm ahead of the base, mounted backwards
        for truth in ([3.2, 1.9, 2.4], [1.0, 0.4, -0.7]):
            ranges, a0, inc = raycast(occupied, origin, compose(truth, mount))
            ranges = ranges+rng.normal(0, .015, len(ranges))
            ranges[rng.random(len(ranges)) < .2] = np.inf
            result = localize(occupied, free, res, origin, scan_points(ranges, a0, inc, .1, 12., mount))
            self.assertTrue(result['accepted'], result)
            self.assertLess(math.dist(result['pose'][:2], truth[:2]), .05)
            self.assertLess(angle_error(result['pose'][2], truth[2]), math.radians(3))

    def test_accepted_pose_keeps_base_in_free_space(self):
        occupied, free, res, origin = room()
        # A wall a few cells thick lines up with scan endpoints just as well from
        # either side; the base may only be placed where the robot can stand.
        ranges, a0, inc = raycast(occupied, origin, [3.2, 1.9, 2.4])
        result = localize(occupied, free, res, origin, scan_points(ranges, a0, inc, .1, 12., [0., 0., 0.]))
        col = int((result['pose'][0]-origin[0])/res)
        row = int((result['pose'][1]-origin[1])/res)
        clearance = int(round(.15/res))
        self.assertFalse(occupied[row-clearance:row+clearance+1, col-clearance:col+clearance+1].any())

    def test_beams_through_mapped_walls_mark_a_wrong_pose(self):
        from edgeai_mapping.global_localization import RayCheck
        occupied, free, res, origin = room()
        truth = [3.2, 1.9, 2.4]
        ranges, a0, inc = raycast(occupied, origin, truth)
        points = scan_points(ranges, a0, inc, .1, 12., [0., 0., 0.])
        rays = RayCheck(occupied, res, origin, points, (0., 0.))
        self.assertLess(rays.crossing(np.array(truth)), .03)
        # Same heading on the other side of the interior L wall.
        self.assertGreater(rays.crossing(np.array([3.2, 0.9, 2.4])), .2)

    def test_symmetric_room_is_reported_ambiguous(self):
        occupied, free, res, origin = room(asymmetric=False)
        ranges, a0, inc = raycast(occupied, origin, [1.5, 1.0, .3])
        result = localize(occupied, free, res, origin, scan_points(ranges, a0, inc, .1, 12., [0., 0., 0.]))
        self.assertFalse(result['accepted'])
        self.assertIn('ambiguous', result['reason'])

    def test_loads_trinary_pgm_with_lowest_row_first(self):
        with tempfile.TemporaryDirectory() as directory:
            image = np.full((3, 4), 254, np.uint8)
            image[0, 1] = 0  # first file row is the highest y
            (Path(directory)/'m.pgm').write_bytes(b'P5\n# c\n4 3\n255\n'+image.tobytes())
            (Path(directory)/'m.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n'
                                                  'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
            occupied, free, _, _ = load_map(Path(directory)/'m.yaml')
            self.assertTrue(occupied[2, 1])
            self.assertEqual(int(occupied.sum()), 1)
            self.assertEqual(int(free.sum()), 11)


if __name__ == '__main__':
    unittest.main()
