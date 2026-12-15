"""Wheel-speed PI for Bashful, independent of ROS for offline checks."""
from dataclasses import dataclass
import math


# Values from Bashful's public wheel odometry and velocity adapter.
HALF_TRACK = .31 / 2
MAX_DUTY = .45


@dataclass
class WheelLoop:
    """Control signed wheel speed with feedforward and bounded integral trim."""
    integral: float = 0.
    previous_duty: float = 0.

    def reset(self):
        self.integral = self.previous_duty = 0.

    def step(self, target, measured, dt):
        if not (all(math.isfinite(x) for x in (target, measured, dt))
                and .001 <= dt <= .12 and abs(target) >= .003):
            self.reset()
            return 0.
        direction = math.copysign(1., target)
        if self.previous_duty * direction < 0:
            self.reset()
            return 0.
        error = abs(target) - direction * measured
        # The existing open-loop adapter uses a one-to-one feedforward.
        # Only integrate when the requested correction can affect the duty.
        provisional = abs(target) + .55 * error + self.integral
        if (0. < provisional < MAX_DUTY or
                (provisional >= MAX_DUTY and error < 0.) or (provisional <= 0. and error > 0.)):
            self.integral = max(-.06, min(.06, self.integral + .6*error*dt))
        duty = max(0., min(MAX_DUTY, abs(target) + .55*error + self.integral))
        # Ramp up, but permit immediate reduction at a stop or on overspeed.
        self.previous_duty = direction * min(duty, abs(self.previous_duty) + .5*dt)
        return self.previous_duty


class DriveLoop:
    def __init__(self):
        self.left, self.right = WheelLoop(), WheelLoop()
        self.yaw_trim = 0.

    def reset(self):
        self.left.reset()
        self.right.reset()
        self.yaw_trim = 0.
        return 0., 0.

    def step(self, target, measured, dt):
        v, w = target
        actual_v, actual_w = measured
        if not all(math.isfinite(x) for x in (v, w, actual_v, actual_w)):
            return self.reset()
        if abs(actual_v) > .45 or abs(actual_w) > 1.40 or not .001 <= dt <= .12:
            return self.reset()
        v, w = max(-.31, min(.31, v)), max(-.91, min(.91, w))
        left = self.left.step(v - HALF_TRACK*w, actual_v - HALF_TRACK*actual_w, dt)
        right = self.right.step(v + HALF_TRACK*w, actual_v + HALF_TRACK*actual_w, dt)
        if abs(v) < .035 or abs(w) > .02 or left*right <= 0.:
            self.yaw_trim = 0.
            return left, right
        # The wheel-speed loops can both saturate below the requested speed.
        # Trim the faster wheel directly, keeping both drives within their limits.
        direction = math.copysign(1., v)
        yaw_error = direction*(actual_w-w)
        self.yaw_trim = max(-.025, min(.025, self.yaw_trim + .20*yaw_error*dt))
        correction = max(-.035, min(.035, .12*yaw_error + self.yaw_trim))
        return (direction*max(0., abs(left)+min(correction, 0.)),
                direction*max(0., abs(right)-max(correction, 0.)))
