"""Synthetic wheel/encoder tests, without ROS or physical motor commands."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/edgeai_hardware'))
from edgeai_drive.velocity import Parameters, WheelVelocity


class WheelVelocityTest(unittest.TestCase):
    def controller(self, **kwargs):
        control = WheelVelocity(Parameters(**kwargs))
        control.receive_encoders(0, 0, 1., 0.)
        control.receive_encoders(0, 0, 1.05, .05)
        return control

    def test_constant_speed_and_rotation_with_unequal_motor_response(self):
        for linear, angular in ((.03, 0.), (-.03, 0.), (0., .15), (0., -.15)):
            with self.subTest(linear=linear, angular=angular):
                control = WheelVelocity(Parameters())
                velocity, travelled = [0., 0.], [0., 0.]
                factor = control.p.ticks_per_revolution / (2 * math.pi * control.p.wheel_radius_m)
                for step in range(241):
                    now = step * .05
                    control.receive_encoders(*(round(x * factor) for x in travelled), now + 1., now)
                    control.receive_command(linear, angular, now)
                    duty = control.step(now)
                    for wheel, gain in enumerate((.65, .5)):
                        self.assertLessEqual(abs(duty[wheel]), control.p.max_duty)
                        velocity[wheel] += .25 * (duty[wheel] * gain - velocity[wheel])
                        travelled[wheel] += velocity[wheel] * .05
                expected = (linear - angular * control.p.wheel_separation_m / 2,
                            linear + angular * control.p.wheel_separation_m / 2)
                for actual, target in zip(velocity, expected):
                    self.assertAlmostEqual(actual, target, delta=.002)

    def test_static_friction_compensation_moves_wheels_through_motor_deadband(self):
        def run(static):
            control = WheelVelocity(Parameters(static_friction_duty=(static, static), integral_limit_duty=.05))
            factor = control.p.ticks_per_revolution / (2 * math.pi * control.p.wheel_radius_m)
            velocity, travelled, peak = [0., 0.], [0., 0.], 0.
            for step in range(121):
                now = step * .05
                control.receive_encoders(*(round(x * factor) for x in travelled), now + 1., now)
                control.receive_command(.05, 0., now)
                duty = control.step(now)
                peak = max(peak, *map(abs, duty))
                for wheel in range(2):
                    # Breakaway needs 0.16 duty at rest; a moving wheel loses 0.04.
                    friction = .16 if abs(velocity[wheel]) < .005 else .04
                    effective = max(0., abs(duty[wheel]) - friction) * math.copysign(1, duty[wheel])
                    velocity[wheel] += .25 * (effective * .8 - velocity[wheel])
                    travelled[wheel] += velocity[wheel] * .05
            return velocity, peak
        stuck, _ = run(0.)
        self.assertTrue(all(abs(v) < .005 for v in stuck))
        moving, peak = run(.1)
        self.assertTrue(all(abs(v - .05) < .005 for v in moving))
        # The boost fades once the wheel moves instead of adding a lasting offset.
        self.assertLess(peak, .25)

    def test_static_friction_is_not_applied_when_stopped(self):
        control = self.controller(static_friction_duty=(.1, .1))
        control.receive_command(0., 0., .05)
        self.assertEqual(control.step(.05), (0., 0.))

    def test_command_and_encoder_watchdogs_zero_output_and_integral(self):
        for stale_command in (True, False):
            control = self.controller()
            control.receive_command(.05, 0., .05)
            self.assertGreater(control.step(.05)[0], 0.)
            now = .1
            while now < .7:
                if stale_command:
                    control.receive_encoders(0, 0, now + 1, now)
                else:
                    control.receive_command(.05, 0., now)
                duty = control.step(now)
                now += .05
            self.assertEqual(duty, (0., 0.))
            self.assertEqual(control.integral, [0., 0.])

    def test_explicit_stop_does_not_keep_integrator_or_ramp_motion(self):
        control = self.controller()
        control.receive_command(.05, 0., .05)
        self.assertGreater(control.step(.05)[0], 0.)
        control.receive_command(0., 0., .1)
        self.assertEqual(control.step(.1), (0., 0.))
        self.assertEqual(control.setpoint, [0., 0.])

    def test_absolute_counts_survive_a_dropped_encoder_sample(self):
        control = WheelVelocity(Parameters(velocity_filter_tau_s=0.))
        control.receive_encoders(0, 0, 1., 0.)
        control.receive_encoders(200, 200, 1.2, .2)
        expected = 200 / .2 * 2 * math.pi * control.p.wheel_radius_m / control.p.ticks_per_revolution
        self.assertAlmostEqual(control.measured[0], expected)
        self.assertFalse(control.receive_encoders(100, 100, 1.1, .3))
        self.assertEqual(control.feedback_time, .2)

    def test_saturated_motor_does_not_wind_up(self):
        control = self.controller(max_duty=.10)
        for tick in range(1, 200):
            now = tick * .05
            control.receive_command(.15, 0., now)
            control.receive_encoders(0, 0, now + 1, now)
            output = control.step(now)
        self.assertTrue(all(abs(x) <= control.p.max_duty for x in output))
        self.assertTrue(all(abs(x) <= control.p.integral_limit_duty for x in control.integral))
        control.receive_command(float('nan'), 0., now)
        self.assertEqual(control.step(now + .05), (0., 0.))

    def test_unlimited_speed_targets_keep_full_command_but_normalize_motor_output(self):
        control = self.controller(max_wheel_acceleration_m_s2=1000.)
        control.receive_command(2., 3., .05)
        expected = (2. - 3. * control.p.wheel_separation_m / 2,
                    2. + 3. * control.p.wheel_separation_m / 2)
        self.assertEqual(control.command, expected)
        duty = control.step(.05)
        self.assertEqual(tuple(control.setpoint), expected)
        self.assertEqual(duty, (1., 1.))

    def test_optional_speed_limits_can_still_be_configured(self):
        control = self.controller(max_linear_m_s=.15, max_angular_rad_s=.5, max_wheel_speed_m_s=.10)
        control.receive_command(2., 3., .05)
        self.assertAlmostEqual(max(map(abs, control.command)), .10)

    def test_feedback_has_no_implicit_speed_ceiling(self):
        control = WheelVelocity(Parameters(velocity_filter_tau_s=0.))
        control.receive_encoders(0, 0, 1., 0.)
        self.assertTrue(control.receive_encoders(10000, 10000, 1.05, .05))
        self.assertGreater(control.measured[0], 1.)


if __name__ == '__main__':
    unittest.main()
