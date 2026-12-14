"""Causal receding-horizon thrust correction for the offline push fixture."""
from __future__ import annotations

from dataclasses import dataclass
from functools import partial
from itertools import product
import math

import numpy as np

from Interaction.simulate_push_contact_feedback import (
    ACTUATOR_MOMENT_MAX, COLLECTIVE_MAX, CONTROL_PERIOD, FF_TIME_CONSTANT, GRAVITY,
    MASS, OPPOSITION_MAX, PAD_BACK, PITCH_INERTIA, TILT_MAX, TILT_SLEW,
    compressive_load, pad_wrench, slider_step,
)


@dataclass(frozen=True)
class RolloutSettings:
    horizon_s: float = .18
    window_s: float = .17
    pulse_s: float = .07
    acceleration_tau_s: float = .12
    move_cost: float = .02
    terminal_cost: float = .20
    motion_guard_m_s: float = 0.


# Include zero explicitly so the policy can continue the blue controller.
THRUST_OPTIONS_N = np.array([0., -.20, -.10, .08, .16, .28, .42, .58])
ATTITUDE_WN = 30.
INNER_DRAG = 1.9 * ATTITUDE_WN
CONTROL_DT = CONTROL_PERIOD
PREDICTION_DT = CONTROL_DT / 2.
FADE_S = .035
HAND_ACCEL_LIMIT_M_S2 = 1.5
ASSIST_MAX_N = .60


class ContactActuatorRollout:
    def __init__(self, settings, fixture, count):
        self.settings = settings
        self.stiffness = 170. * fixture.pad_scale
        self.damping = fixture.damping_ns_m
        self.slider_position, self.slider_speed, self.motor_moment, self.counter_moment = np.zeros((4, count))
        self.first_contact = np.full(count, np.inf)
        self.previous_hand = None
        self.choice = np.zeros(count)
        self.hand_motion_estimate = np.zeros(count)
        self.tick = 0
        self.motor_alpha = -math.expm1(-CONTROL_DT / FF_TIME_CONSTANT)

    def update(self, sample):
        motion = np.maximum(0., sample.hand_speed) + .09 * np.maximum(0., sample.hand_acceleration)
        self.hand_motion_estimate += .35 * (motion - self.hand_motion_estimate)
        if self.previous_hand is not None:
            hand_pos, hand_speed = self.previous_hand
            force = compressive_load(.5 * (hand_pos + sample.hand_pos) - self.slider_position,
                                     .5 * (hand_speed + sample.hand_speed) - self.slider_speed,
                                     self.stiffness, self.damping)
            self.slider_position, self.slider_speed, *_ = slider_step(
                self.slider_position, self.slider_speed, force, CONTROL_DT)
        self.previous_hand = sample.hand_pos, sample.hand_speed
        pitch_request = PITCH_INERTIA * (ATTITUDE_WN**2 * (sample.tilt_cmd - sample.pitch)
                                        - INNER_DRAG * sample.pitch_rate)
        self.motor_moment += self.motor_alpha * (
            np.clip(pitch_request, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX) - self.motor_moment)
        estimate = sample.push_height * sample.force - sample.hand_moment
        self.counter_moment += self.motor_alpha * (np.where(sample.contact, -.50 * estimate, 0.) - self.counter_moment)
        just_detected = sample.contact & ~np.isfinite(self.first_contact)
        self.first_contact[just_detected] = sample.time_s
        age = sample.time_s - self.first_contact
        active = sample.contact & (age < self.settings.window_s)
        due = active & ((self.tick % 2 == 0) | just_detected)
        if np.any(due):
            self.choice = np.where(due, self.select_thrust(sample, age), self.choice)
        self.tick += 1
        fade = np.clip((self.settings.window_s - age) / FADE_S, 0., 1.)
        return np.where(active, fade * self.choice, 0.)

    def select_thrust(self, sample, age):
        settings = self.settings
        options = THRUST_OPTIONS_N[:, None]
        if settings.motion_guard_m_s:
            authority = np.clip(1. - 7. * (self.hand_motion_estimate - settings.motion_guard_m_s), .25, 1.)
            # A faster hand leaves less time to settle before the contact weakens.
            options = np.minimum(options, 0.) + np.maximum(options, 0.) * authority
        shape = (len(options), len(sample.force))
        position, speed, pitch, rate = (
            np.broadcast_to(state, shape) for state in
            (sample.drone_pos, sample.drone_speed, sample.pitch, sample.pitch_rate)
        )
        motor_moment, counter = self.motor_moment[None, :], self.counter_moment[None, :]
        command = sample.tilt_cmd[None, :]
        height = sample.push_height[None, :]
        hand_pos, hand_speed = sample.hand_pos, np.maximum(0., sample.hand_speed)
        hand_accel = np.clip(sample.hand_acceleration, -HAND_ACCEL_LIMIT_M_S2, HAND_ACCEL_LIMIT_M_S2)
        slider_pos, slider_speed = self.slider_position, self.slider_speed
        shadow_force = compressive_load(hand_pos - slider_pos, hand_speed - slider_speed, self.stiffness, self.damping)
        reference_offset = sample.reference - shadow_force
        filtered_force = sample.force[None, :]
        force_rate = np.zeros_like(filtered_force)
        motor_alpha = -math.expm1(-PREDICTION_DT / FF_TIME_CONSTANT)
        accel_decay = math.exp(-PREDICTION_DT / settings.acceleration_tau_s)
        tracking_cost = np.zeros((len(options), len(sample.force)))
        for step in range(round(settings.horizon_s / PREDICTION_DT)):
            t = step * PREDICTION_DT
            reference_force = np.maximum(0., shadow_force + math.exp(-t / .045) * reference_offset)
            sensor_force, _, moment = pad_wrench(position, speed, pitch, rate, height,
                                                  hand_pos, hand_speed, self.stiffness, self.damping)
            contact_force = -sensor_force
            # The early forecast is weighted by force so a candidate cannot
            # improve its score simply by matching the unloaded tail.
            tracking_cost += (1. + 3. * reference_force) * (contact_force - reference_force)**2
            if step % 2 == 0:
                previous_force = filtered_force
                filtered_force = previous_force + .38 * (contact_force - previous_force)
                force_rate = force_rate + .45 * ((filtered_force - previous_force) / CONTROL_DT - force_rate)
                lever = -PAD_BACK * np.sin(pitch) + height * np.cos(pitch)
                airframe_pad_pos = position + PAD_BACK * (np.cos(pitch) - 1.) + height * np.sin(pitch)
                relative_speed = hand_speed - (speed + lever * rate)
                compression_error = hand_pos - airframe_pad_pos - reference_force / self.stiffness
                base = (.90 * reference_force - .03 * force_rate
                        - MASS * (.90 * hand_accel + 4. * compression_error + 3.6 * relative_speed))
                if step == 0:
                    base = sample.base_opposition
                pulse_fade = np.clip((settings.pulse_s - t) / FADE_S, 0., 1.)
                onset_fade = np.clip((settings.window_s - age - t) / FADE_S, 0., 1.)
                request = np.clip(base + options * pulse_fade * onset_fade, -ASSIST_MAX_N, OPPOSITION_MAX)
                desired = np.clip(np.arctan(-request / (MASS * GRAVITY)), -TILT_MAX, TILT_MAX)
                command = command + np.clip(desired - command, -TILT_SLEW * CONTROL_DT, TILT_SLEW * CONTROL_DT)
            pitch_request = PITCH_INERTIA * (ATTITUDE_WN**2 * (command - pitch) - INNER_DRAG * rate)
            motor_moment = motor_moment + motor_alpha * (
                np.clip(pitch_request, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX) - motor_moment)
            counter = counter + motor_alpha * (-.50 * moment - counter)
            applied = np.clip(motor_moment + counter, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX)
            angular_accel = (applied + moment) / PITCH_INERTIA
            theta_midpoint = pitch + .5 * PREDICTION_DT * rate
            collective = np.minimum(COLLECTIVE_MAX, MASS * GRAVITY / np.maximum(.05, np.cos(theta_midpoint)))
            acceleration = (collective * np.sin(theta_midpoint) + contact_force) / MASS - .12 * speed
            position = position + PREDICTION_DT * (speed + .5 * PREDICTION_DT * acceleration)
            pitch = pitch + PREDICTION_DT * (rate + .5 * PREDICTION_DT * angular_accel)
            speed = speed + PREDICTION_DT * acceleration
            rate = rate + PREDICTION_DT * angular_accel
            slider_pos, slider_speed, *_ = slider_step(slider_pos, slider_speed, shadow_force, PREDICTION_DT)
            next_hand_speed = np.maximum(0., hand_speed + PREDICTION_DT * hand_accel)
            hand_pos = hand_pos + .5 * PREDICTION_DT * (hand_speed + next_hand_speed)
            hand_speed = next_hand_speed
            hand_accel = hand_accel * accel_decay
            shadow_force = compressive_load(hand_pos - slider_pos, hand_speed - slider_speed,
                                            self.stiffness, self.damping)
        tracking_cost /= round(settings.horizon_s / PREDICTION_DT)
        # Penalize departures from the unmodified trajectory at the end of
        # the horizon so an onset improvement does not require a long recovery.
        terminal = ((self.stiffness * (position - position[0]))**2
                    + (2. * (speed - speed[0]))**2 + (MASS * GRAVITY * (pitch - pitch[0]))**2)
        cost = tracking_cost + settings.move_cost * options**2 + settings.terminal_cost * terminal
        return np.take_along_axis(np.broadcast_to(options, shape), np.argmin(cost, axis=0)[None, :], axis=0)[0]


def tuning_candidates():
    for horizon, window, pulse, accel_tau, terminal in product(
        (.14, .19), (.13, .18, .22), (.05, .08), (.09, .16), (.10, .38)
    ):
        settings = RolloutSettings(horizon, window, pulse, accel_tau, terminal_cost=terminal)
        yield settings, partial(ContactActuatorRollout, settings)
    for horizon, window, pulse, accel_tau in product(
        (.11, .13, .15), (.11, .14), (.04, .06), (.16, .22)
    ):
        settings = RolloutSettings(horizon, window, pulse, accel_tau, terminal_cost=.18)
        yield settings, partial(ContactActuatorRollout, settings)
    for horizon, window, pulse, guard in product(
        (.13, .15), (.12, .17), (.05, .07), (.07, .11)
    ):
        settings = RolloutSettings(horizon, window, pulse, .16, terminal_cost=.18, motion_guard_m_s=guard)
        yield settings, partial(ContactActuatorRollout, settings)
