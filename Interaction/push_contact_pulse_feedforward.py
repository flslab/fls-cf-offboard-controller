"""Causal inversion of the actuator response for push-onset force tracking."""
from __future__ import annotations

from dataclasses import dataclass
from itertools import product
import math

import numpy as np
from scipy.linalg import expm

from Interaction.simulate_push_contact_feedback import (
    ACTUATOR_MOMENT_MAX, CONTROL_PERIOD, FF_TIME_CONSTANT, GRAVITY, MASS,
    OPPOSITION_MAX, PITCH_INERTIA, REFERENCE_OBJECT, TILT_MAX, compressive_load, slider_step,
)


@dataclass(frozen=True)
class InversePulseSettings:
    """Settings for a bounded feedforward pulse following detected contact."""

    horizon_s: float = .09
    window_s: float = .14
    gain: float = .55
    max_extra_n: float = .33
    recovery_gain: float = .65
    recovery_start_s: float = .11
    desired_acceleration_weight: float = 1.
    servo_wn_rad_s: float = 30.
    contact_moment_fraction: float = .5

    def __call__(self, fixture, count):
        return InversePulse(self, fixture, count)


def pulse_parameter_grid():
    """Sweep advance, pulse duration and strength, and return-to-baseline terms."""
    for horizon, window, gain, recovery, inertia_weight in product(
        (.06, .09, .12), (.10, .14), (.30, .55, .85, 1.1), (0., .65), (.55, 1.)
    ):
        yield InversePulseSettings(horizon, window, gain, recovery_gain=recovery,
                                   desired_acceleration_weight=inertia_weight)
    for recovery in (0., .65):
        yield InversePulseSettings(.06, .06, 1.1, max_extra_n=.23, recovery_gain=recovery)
        yield InversePulseSettings(.06, .10, .45, max_extra_n=.23, recovery_gain=recovery)


def tuning_candidates():
    """Yield reportable settings and their simulation controller factories."""
    for settings in pulse_parameter_grid():
        yield settings, settings


class InversePulse:
    """Use a virtual-slider forecast and the current pitch state to lead thrust.

    The linear actuator forecast uses pitch, pitch rate and estimated motor
    angular acceleration as states. A filtered estimate of contact moment
    supplies an external disturbance. All inputs are from the current tick or
    prior ones. Commands are still limited by the full simulation afterward.
    """

    def __init__(self, settings, fixture, count):
        self.settings = settings
        self.stiffness = 170. * fixture.pad_scale
        self.damping = fixture.damping_ns_m
        self.position, self.velocity, self.motor, self.hand_accel, self.recovery = np.zeros((5, count))
        self.onset = np.full(count, np.inf)
        self.previous_hand = None

        wn = settings.servo_wn_rad_s
        motor_tau = FF_TIME_CONSTANT
        # State [theta, theta_rate, inertial motor acceleration]. Inputs are
        # desired angle and net contact angular acceleration respectively.
        augmented = np.array([[0., 1., 0., 0., 0.],
                              [0., 0., 1., 0., 1.],
                              [-wn**2 / motor_tau, -1.9 * wn / motor_tau,
                               -1. / motor_tau, wn**2 / motor_tau, 0.],
                              [0., 0., 0., 0., 0.],
                              [0., 0., 0., 0., 0.]])
        self.horizon_steps = max(1, round(settings.horizon_s / CONTROL_PERIOD))
        self.pitch_response = expm(augmented * (self.horizon_steps * CONTROL_PERIOD))[0]
        self.motor_limit = ACTUATOR_MOMENT_MAX / PITCH_INERTIA
        self.motor_fraction = -math.expm1(-CONTROL_PERIOD / motor_tau)
        self.recovery_fraction = -math.expm1(-CONTROL_PERIOD / .06)

    def _advance_slider(self, hand_position, hand_speed, virtual_position, virtual_speed):
        force = compressive_load(hand_position - virtual_position, hand_speed - virtual_speed,
                                 self.stiffness, self.damping)
        position, speed, inertia, *_ = slider_step(virtual_position, virtual_speed, force, CONTROL_PERIOD)
        return force, position, speed, inertia / REFERENCE_OBJECT.mass_kg

    def _forecast_slider(self, sample):
        hand_pos, speed = sample.hand_pos, np.maximum(0., sample.hand_speed)
        position, velocity = self.position, self.velocity
        for _ in range(self.horizon_steps):
            _, position, velocity, _ = self._advance_slider(hand_pos, speed, position, velocity)
            next_speed = np.maximum(0., speed + CONTROL_PERIOD * self.hand_accel)
            hand_pos = hand_pos + .5 * CONTROL_PERIOD * (speed + next_speed)
            speed = next_speed
        force, _, _, accel = self._advance_slider(hand_pos, speed, position, velocity)
        return force, velocity, accel

    def update(self, sample):
        cfg = self.settings
        if self.previous_hand is not None:
            pos, vel = self.previous_hand
            _, self.position, self.velocity, _ = self._advance_slider(
                .5 * (pos + sample.hand_pos), .5 * (vel + sample.hand_speed), self.position, self.velocity)
        self.previous_hand = (sample.hand_pos, sample.hand_speed)
        self.hand_accel += .45 * (np.clip(sample.hand_acceleration, -1.2, 1.2) - self.hand_accel)

        wn = cfg.servo_wn_rad_s
        last_base_accel = (wn**2 * (sample.tilt_cmd - sample.pitch) - 1.9 * wn * sample.pitch_rate)
        self.motor += self.motor_fraction * (np.clip(last_base_accel, -self.motor_limit, self.motor_limit)
                                              - self.motor)
        self.onset = np.where(sample.contact, np.minimum(self.onset, sample.time_s), self.onset)
        elapsed = sample.time_s - self.onset
        pulse_weight = np.where(sample.contact, np.clip((cfg.window_s - elapsed) / .035, 0., 1.), 0.)
        boost = np.zeros_like(self.motor)
        if np.any(pulse_weight):
            force, velocity, acceleration = self._forecast_slider(sample)
            force_now = compressive_load(sample.hand_pos - self.position, sample.hand_speed - self.velocity,
                                        self.stiffness, self.damping)
            # Anchor prediction to the benchmark's current reference while
            # estimating only the future change from observed hand samples.
            force = np.clip(sample.reference + force - force_now, 0., 1.)
            opposition = (force - MASS * (cfg.desired_acceleration_weight * acceleration + .12 * velocity))
            theta_goal = np.arctan(-opposition / (MASS * GRAVITY))

            a, b, c, command_gain, disturbance_gain = self.pitch_response
            disturbance = cfg.contact_moment_fraction * (sample.push_height * sample.force - sample.hand_moment)
            theta_free = a * sample.pitch + b * sample.pitch_rate + c * self.motor
            theta_free += disturbance_gain * disturbance / PITCH_INERTIA
            required_angle = np.clip((theta_goal - theta_free) / command_gain, -TILT_MAX, TILT_MAX)
            required_opposition = np.minimum(OPPOSITION_MAX, -MASS * GRAVITY * np.tan(required_angle))
            boost = pulse_weight * np.clip(cfg.gain * (required_opposition - sample.base_opposition),
                                           0., cfg.max_extra_n)

        # The empirical washout is confined to the transient. Integrating the
        # boost causally avoids leaving a large extra impulse after the peak.
        self.recovery += self.recovery_fraction * (boost - self.recovery)
        recovery_weight = np.clip((elapsed - cfg.recovery_start_s) / .035, 0., 1.)
        recovery_weight *= np.clip((cfg.window_s + .12 - elapsed) / .06, 0., 1.)
        return np.where(sample.contact, boost - cfg.recovery_gain * recovery_weight * self.recovery, 0.)
