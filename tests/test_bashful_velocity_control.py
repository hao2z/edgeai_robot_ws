import unittest

from edgeai_autonomy.bashful_velocity_control import DriveLoop, MAX_DUTY


class BashfulFeedbackTests(unittest.TestCase):
    def test_corrects_wheel_speed_difference(self):
        drive = DriveLoop()
        for _ in range(20):
            left, right = drive.step((.07, 0.), (.05, .14), .02)
        self.assertGreater(left, right)
        self.assertLessEqual(max(abs(left), abs(right)), MAX_DUTY)

    def test_straight_yaw_trim_can_reduce_duty_at_saturation(self):
        for direction in (1., -1.):
            drive = DriveLoop()
            for _ in range(35):
                left, right = drive.step((direction*.26, 0.), (direction*.18, direction*.09), .02)
            self.assertAlmostEqual(abs(left), MAX_DUTY)
            self.assertLess(abs(right), MAX_DUTY-.01)
            self.assertEqual(drive.step((0., 0.), (0., 0.), .02), (0., 0.))
            self.assertEqual(drive.yaw_trim, 0.)

    def test_spin_builds_torque_and_stops_immediately(self):
        drive = DriveLoop()
        for _ in range(20):
            left, right = drive.step((0., .5), (0., 0.), .02)
        self.assertLess(left, -.0775)
        self.assertGreater(right, .0775)
        self.assertEqual(drive.step((0., 0.), (0., .3), .02), (0., 0.))

    def test_overspeed_and_long_timer_gap_zero_both_wheels(self):
        drive = DriveLoop()
        self.assertEqual(drive.step((.25, 0.), (.40, 0.), .02), (0., 0.))
        self.assertEqual(drive.step((.25, 0.), (0., 0.), .15), (0., 0.))

    def test_thin_cable_filter_removes_cable_but_keeps_box(self):
        import math
        import numpy as np
        from edgeai_autonomy.guard import filter_thin_scan
        n = 360
        inc = math.tau / n
        ranges = np.full(n, 2.0, dtype=float)
        # 3-ray cable in rear-left quadrant (135°, 0.22 m) -> must be removed (+inf)
        ranges[135:138] = 0.22
        # 3-ray thin partition edge in front (10°, 0.30 m) -> must be PRESERVED
        ranges[10:13] = 0.30
        # 40-ray box at 0.35 m (~24 cm wide) -> must be preserved
        ranges[200:240] = 0.35
        filtered = filter_thin_scan(ranges, inc, 0.05, angle_min=0.0)
        self.assertTrue(np.all(np.isposinf(filtered[135:138])))
        self.assertTrue(np.allclose(filtered[10:13], 0.30))
        self.assertTrue(np.allclose(filtered[200:240], 0.35))

    def test_reversal_has_a_zero_cycle(self):
        drive = DriveLoop()
        drive.step((.09, 0.), (0., 0.), .02)
        self.assertEqual(drive.step((-.09, 0.), (0., 0.), .02), (0., 0.))
