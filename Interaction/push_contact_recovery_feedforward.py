"""Contact-gated onset feedforward with a causal shadow-state recovery."""
from __future__ import annotations

from dataclasses import dataclass
from itertools import product
import math

import numpy as np

from Interaction.simulate_push_contact_feedback import (
    ACTUATOR_MOMENT_MAX, COLLECTIVE_MAX, CONTROL_PERIOD, FF_TIME_CONSTANT, GRAVITY,
    MASS, OPPOSITION_MAX, PAD_BACK, PITCH_INERTIA, TILT_MAX, TILT_SLEW, pad_wrench,
)


@dataclass(frozen=True)
class RecoveryPulseSettings:
    floor_n: float = .55
    boost_s: float = .08
    recovery_delay_s: float = .02
    recovery_window_s: float = .22
    recovery_rate_s_inv: float = 17.
    recovery_limit_n: float = .30
    pitch_gain_n_rad: float = .10
    height_gain_n_m: float = 0.
    taper_s: float = .02
    height_duration_gain_s_m: float = 0.
    motion_guard_m_s: float = 0.

    def __call__(self, fixture, count):
        return ShadowRecoveryPulse(self, fixture, count)


class ShadowRecoveryPulse:
    """Apply onset opposition, then drive the predicted displacement error back to zero."""

    def __init__(self, settings, fixture, count):
        self.settings = settings
        self.k = fixture.pad_scale * 170.
        self.c = fixture.damping_ns_m
        self.pos, self.speed, self.tilt, self.rate, self.motor, self.counter, self.command = np.zeros((7, 2, count))
        self.detected_s = np.full(count, np.inf)
        self.last_opp = np.zeros((2, count))
        self.motion = np.zeros(count)
        self.last_hand = None
        self.dt = CONTROL_PERIOD / 2.
        self.motor_alpha = -math.expm1(-self.dt / FF_TIME_CONSTANT)

    def _propagate(self, hand_pos, hand_speed, height, ongoing):
        desired = np.clip(np.arctan(-self.last_opp / (MASS * GRAVITY)), -TILT_MAX, TILT_MAX)
        self.command += np.clip(desired - self.command, -TILT_SLEW * CONTROL_PERIOD, TILT_SLEW * CONTROL_PERIOD)
        for substep in range(2):
            fraction = .25 + .5 * substep
            old_pos, old_speed = self.last_hand
            pad_pos = old_pos + fraction * (hand_pos - old_pos)
            pad_speed = old_speed + fraction * (hand_speed - old_speed)
            force, _, moment = pad_wrench(self.pos, self.speed, self.tilt, self.rate, height,
                                           pad_pos, pad_speed, self.k, self.c)
            force = np.where(ongoing, -force, 0.)
            moment = np.where(ongoing, moment, 0.)
            requested = PITCH_INERTIA * (900. * (self.command - self.tilt) - 57. * self.rate)
            self.motor += self.motor_alpha * (np.clip(requested, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX)
                                               - self.motor)
            self.counter += self.motor_alpha * (-.5 * moment - self.counter)
            applied = np.clip(self.motor + self.counter, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX)
            alpha = (applied + moment) / PITCH_INERTIA
            midpoint = self.tilt + .5 * self.dt * self.rate
            collective = np.minimum(COLLECTIVE_MAX, MASS * GRAVITY / np.maximum(.05, np.cos(midpoint)))
            accel = (force + collective * np.sin(midpoint)) / MASS - .12 * self.speed
            self.pos += self.dt * (self.speed + .5 * self.dt * accel)
            self.speed += self.dt * accel
            self.tilt += self.dt * (self.rate + .5 * self.dt * alpha)
            self.rate += self.dt * alpha

    def update(self, sample):
        settings = self.settings
        motion = np.maximum(0., sample.hand_speed) + .09 * np.maximum(0., sample.hand_acceleration)
        self.motion += .35 * (motion - self.motion)
        active = sample.contact & (sample.time_s - self.detected_s < settings.recovery_window_s)
        if self.last_hand is not None and np.any(active):
            self._propagate(sample.hand_pos, sample.hand_speed, sample.push_height, active)
        just_detected = sample.contact & np.isinf(self.detected_s)
        self.detected_s[just_detected] = sample.time_s
        if np.any(just_detected):
            for state, observed in ((self.pos, sample.drone_pos), (self.speed, sample.drone_speed),
                                    (self.tilt, sample.pitch), (self.rate, sample.pitch_rate),
                                    (self.command, sample.tilt_cmd)):
                state[:, just_detected] = observed[just_detected]

        age = sample.time_s - self.detected_s
        floor = np.clip(settings.floor_n + settings.height_gain_n_m * sample.push_height, 0., OPPOSITION_MAX)
        boost_time = np.clip(settings.boost_s - settings.height_duration_gain_s_m * sample.push_height, .03, .15)
        boost_weight = np.clip((boost_time - age) / settings.taper_s, 0., 1.)
        boost = boost_weight * np.maximum(0., floor - sample.base_opposition)

        pad_pos = self.pos + PAD_BACK * (np.cos(self.tilt) - 1.) + sample.push_height * np.sin(self.tilt)
        lever = -PAD_BACK * np.sin(self.tilt) + sample.push_height * np.cos(self.tilt)
        pad_speed = self.speed + lever * self.rate
        delta_x, delta_v = pad_pos[1] - pad_pos[0], pad_speed[1] - pad_speed[0]
        wn = settings.recovery_rate_s_inv
        correction = MASS * (wn**2 * delta_x + 1.6 * wn * delta_v)
        correction += settings.pitch_gain_n_rad * (self.tilt[1] - self.tilt[0])
        recovery_weight = np.clip((age - boost_time - settings.recovery_delay_s) / .02, 0., 1.)
        recovery_weight *= np.clip((settings.recovery_window_s - age) / .035, 0., 1.)
        recovery = recovery_weight * np.clip(correction, -settings.recovery_limit_n, settings.recovery_limit_n)
        authority = np.clip(1. - (self.motion - settings.motion_guard_m_s) / .065, 0., 1.) if settings.motion_guard_m_s else 1.
        extra = np.where(sample.contact, authority * (boost + recovery), 0.)
        self.last_opp[0] = np.clip(sample.base_opposition, -.60, OPPOSITION_MAX)
        self.last_opp[1] = np.clip(sample.base_opposition + extra, -.60, OPPOSITION_MAX)
        self.last_hand = sample.hand_pos, sample.hand_speed
        return extra


def tuning_candidates():
    for floor, boost, rate, height_duration, motion_guard in product(
        (.26, .36, .50), (.06, .09), (2., 4.), (0., .55), (.04, .07, .10, .13)
    ):
        settings = RecoveryPulseSettings(floor, boost, 0., .20, rate, recovery_limit_n=.10,
                                         pitch_gain_n_rad=0., height_duration_gain_s_m=height_duration,
                                         motion_guard_m_s=motion_guard)
        yield settings, settings
