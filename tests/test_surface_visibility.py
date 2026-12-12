"""Occlusion-aware survey coverage, without simulator or target coordinates."""
import unittest
import numpy as np
from edgeai_autonomy.geometry import coverage_goals, visible_surface_cells


class SurfaceVisibilityTests(unittest.TestCase):
    def test_endpoint_allowed_but_intermediate_thin_wall_blocks(self):
        grid = np.zeros((12, 12), dtype=int)
        grid[4, 9] = 100
        cells = [(4, 9)]
        self.assertTrue(visible_surface_cells(grid, .1, (0, 0), (.15, .45), cells)[0])
        grid[4, 5] = 100
        self.assertFalse(visible_surface_cells(grid, .1, (0, 0), (.15, .45), cells)[0])
        grid[4, 5] = -1
        self.assertFalse(visible_surface_cells(grid, .1, (0, 0), (.15, .45), cells)[0])

    def test_corner_touch_is_not_a_gap(self):
        grid = np.zeros((8, 8), dtype=int)
        grid[6, 6] = 100
        grid[1, 2] = 100
        self.assertFalse(visible_surface_cells(grid, 1., (0, 0), (1.5, 1.5), [(6, 6)], 10)[0])

    def test_nearby_mutually_visible_scans_have_different_hidden_surfaces(self):
        grid = np.zeros((12, 12), dtype=int)
        grid[:5, 5] = 100
        grid[4, 8] = 100
        old, new = (.45, .45), (.45, .65)
        surface = [(4, 8)]
        self.assertFalse(visible_surface_cells(grid, .1, (0, 0), old, surface)[0])
        self.assertTrue(visible_surface_cells(grid, .1, (0, 0), new, surface)[0])
        seen = visible_surface_cells(grid, .1, (0, 0), new, surface)
        self.assertFalse((visible_surface_cells(grid, .1, (0, 0), new, surface) & ~seen).any())

    def test_range_and_outside_unknown_viewpoint(self):
        grid = np.zeros((10, 10), dtype=int)
        grid[5, 8] = 100
        self.assertFalse(visible_surface_cells(grid, 1, (0, 0), (1.5, 5.5), [(5, 8)], 4)[0])
        self.assertFalse(visible_surface_cells(grid, 1, (0, 0), (-1, 5.5), [(5, 8)])[0])
        grid[5, 1] = -1
        self.assertFalse(visible_surface_cells(grid, 1, (0, 0), (1.5, 5.5), [(5, 8)], 10)[0])

    def test_optional_mode_preserves_legacy_and_reports_positive_gain(self):
        grid = np.zeros((50, 50), dtype=int)
        grid[[0, -1], :] = 100
        grid[:, [0, -1]] = 100
        args = (grid, .1, (0, 0), (1., 1., 0.), [])
        legacy = coverage_goals(*args)
        self.assertEqual(legacy, coverage_goals(*args, visibility_range=None))
        self.assertTrue(legacy)
        self.assertNotIn('surface_gain', legacy[0])
        goals = coverage_goals(*args, visibility_range=4.)
        self.assertTrue(goals)
        self.assertTrue(all(g['surface_gain'] > 0 for g in goals))
        destination = (goals[0]['frontier_x'], goals[0]['frontier_y'])
        after = coverage_goals(*args[:-1], [destination], visibility_range=4.)
        self.assertFalse(any(np.linalg.norm(np.array(destination)-[g['frontier_x'],g['frontier_y']]) < .1 for g in after))


if __name__ == '__main__':
    unittest.main()
