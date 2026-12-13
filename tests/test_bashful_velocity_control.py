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
            for _ in range(25):
                left, right = drive.step((direction*.10, 0.), (direction*.07, direction*.09), .02)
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
        self.assertEqual(drive.step((.1, 0.), (.15, 0.), .02), (0., 0.))
        self.assertEqual(drive.step((.1, 0.), (0., 0.), .15), (0., 0.))

    def test_reversal_has_a_zero_cycle(self):
        drive = DriveLoop()
        drive.step((.09, 0.), (0., 0.), .02)
        self.assertEqual(drive.step((-.09, 0.), (0., 0.), .02), (0., 0.))
