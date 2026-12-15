"""Pure encoder-feedback wheel velocity controller, independent of ROS."""
from dataclasses import dataclass
import math


@dataclass
class Parameters:
    wheel_radius_m: float = .04921
    wheel_separation_m: float = .31
    ticks_per_revolution: float = 3072.
    encoder_signs: tuple = (1, 1)
    motor_signs: tuple = (1, 1)
    max_linear_m_s: float | None = None
    max_angular_rad_s: float | None = None
    max_wheel_speed_m_s: float | None = None
    max_wheel_acceleration_m_s2: float | None = None
    max_duty: float = 1.
    feedforward_duty_per_m_s: tuple = (1., 1.)
    kp: tuple = (.6, .6)
    ki: tuple = (.8, .8)
    integral_limit_duty: float = .05
    # Motor deadband (static friction) compensation: duty added in the direction
    # of a moving wheel setpoint, so small speed commands still turn the wheel.
    static_friction_duty: tuple = (0., 0.)
    static_friction_min_speed_m_s: float = .005
    velocity_filter_tau_s: float = .08
    control_rate_hz: float = 20.
    command_timeout_s: float = .3
    encoder_timeout_s: float = .5
    max_feedback_speed_m_s: float | None = None
    max_control_gap_s: float = .2
    ownership_settle_s: float = 1.

    def __post_init__(self):
        optional_limits = ('max_linear_m_s', 'max_angular_rad_s', 'max_wheel_speed_m_s',
                           'max_feedback_speed_m_s', 'max_wheel_acceleration_m_s2')
        for name, value in vars(self).items():
            if name in optional_limits and value is None:
                continue
            if isinstance(value, (tuple, list)):
                if len(value) != 2 or not all(math.isfinite(x) for x in value):
                    raise ValueError(f'{name} must contain two finite values')
            elif not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        for name in ('wheel_radius_m', 'wheel_separation_m', 'ticks_per_revolution', 'max_duty',
                     'control_rate_hz', 'command_timeout_s', 'encoder_timeout_s',
                     'max_control_gap_s'):
            if getattr(self, name) <= 0:
                raise ValueError(f'{name} must be positive')
        for name in optional_limits:
            if getattr(self, name) is not None and getattr(self, name) <= 0:
                raise ValueError(f'{name} must be positive or null (unlimited)')
        if self.max_duty > 1:
            raise ValueError('max_duty cannot exceed 1')
        for signs in (self.encoder_signs, self.motor_signs):
            if any(x not in (-1, 1) for x in signs):
                raise ValueError('Encoder/motor signs must be -1 or +1')
        if any(x < 0 for pair in (self.kp, self.ki, self.feedforward_duty_per_m_s,
                                  self.static_friction_duty) for x in pair):
            raise ValueError('PI/feedforward/static friction gains must be nonnegative')
        if any(x >= self.max_duty for x in self.static_friction_duty):
            raise ValueError('static_friction_duty must stay below max_duty')


def clamp(value, limit):
    return value if limit is None else max(-limit, min(limit, value))


class WheelVelocity:
    def __init__(self, parameters):
        self.p = parameters
        self.command = (0., 0.)
        self.command_time = None
        self.feedback_time = None
        self.previous_encoder = None
        self.measured = [0., 0.]
        self.setpoint = [0., 0.]
        self.integral = [0., 0.]
        self.control_time = None
        self.status = 'waiting_for_feedback'

    def receive_command(self, linear, angular, now):
        if not all(math.isfinite(x) for x in (linear, angular, now)):
            self.command_time = None
            self.command = (0., 0.)
            return False
        linear = clamp(linear, self.p.max_linear_m_s)
        angular = clamp(angular, self.p.max_angular_rad_s)
        wheels = (linear - angular * self.p.wheel_separation_m / 2,
                  linear + angular * self.p.wheel_separation_m / 2)
        scale = 1. if self.p.max_wheel_speed_m_s is None else max(
            1., max(map(abs, wheels)) / self.p.max_wheel_speed_m_s)
        self.command = tuple(x / scale for x in wheels)
        self.command_time = now
        return True

    def receive_encoders(self, left, right, stamp, now):
        if not all(math.isfinite(x) for x in (left, right, stamp, now)):
            self.feedback_time = None
            return False
        current = (left, right, stamp)
        previous = self.previous_encoder
        if previous is not None and stamp <= previous[2]:
            return False
        self.previous_encoder = current
        if previous is None or stamp - previous[2] > self.p.encoder_timeout_s:
            self.feedback_time = None
            return False
        dt = stamp - previous[2]
        factor = 2 * math.pi * self.p.wheel_radius_m / self.p.ticks_per_revolution / dt
        # Absolute counters retain all motion even if an encoder sample is lost.
        speeds = [(current[i] - previous[i]) * factor * self.p.encoder_signs[i] for i in range(2)]
        if self.p.max_feedback_speed_m_s is not None and any(
                abs(x) > self.p.max_feedback_speed_m_s for x in speeds):
            self.feedback_time = None
            return False
        alpha = dt / (self.p.velocity_filter_tau_s + dt)
        self.measured = speeds if self.feedback_time is None else [
            self.measured[i] + alpha * (speeds[i] - self.measured[i]) for i in range(2)]
        self.feedback_time = now
        return True

    def reset(self, reason):
        self.status = reason
        self.setpoint = [0., 0.]
        self.integral = [0., 0.]
        return (0., 0.)

    def step(self, now):
        dt = 1 / self.p.control_rate_hz if self.control_time is None else now - self.control_time
        self.control_time = now
        if not math.isfinite(now) or dt <= 0 or dt > self.p.max_control_gap_s:
            return self.reset('control_gap')
        if self.feedback_time is None or now - self.feedback_time > self.p.encoder_timeout_s:
            return self.reset('encoder_stale')
        if self.command_time is None or now - self.command_time > self.p.command_timeout_s:
            return self.reset('command_stale')
        if self.command == (0., 0.):
            return self.reset('stopped')
        self.status = 'tracking'
        output = []
        for i in range(2):
            self.setpoint[i] += clamp(self.command[i] - self.setpoint[i], None if self.p.max_wheel_acceleration_m_s2 is None else self.p.max_wheel_acceleration_m_s2 * dt)
            error = self.setpoint[i] - self.measured[i]
            proposed = clamp(self.integral[i] + self.p.ki[i] * error * dt, self.p.integral_limit_duty)
            feedforward = self.p.feedforward_duty_per_m_s[i] * self.setpoint[i]
            if abs(self.setpoint[i]) >= self.p.static_friction_min_speed_m_s:
                # Breakaway only: full boost while the wheel is still, fading to
                # zero as its measured speed reaches the setpoint (PI does the rest).
                moving = max(0., self.measured[i] * math.copysign(1., self.setpoint[i]))
                share = max(0., 1. - moving / abs(self.setpoint[i]))
                feedforward += math.copysign(self.p.static_friction_duty[i] * share, self.setpoint[i])
            raw = feedforward + self.p.kp[i] * error + proposed
            if abs(raw) <= self.p.max_duty or error * raw < 0:
                self.integral[i] = proposed
            duty = clamp(feedforward + self.p.kp[i] * error + self.integral[i], self.p.max_duty)
            output.append(duty * self.p.motor_signs[i])
        return tuple(output)
