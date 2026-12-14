"""Offline push-phase force control against an instrumented, compliant pad.

The hand drives a unilateral two-point pad in the horizontal direction. The
planar airframe translates and pitches under thrust and contact loads. Altitude
is held ideally. Feedback uses delayed, noisy measurements. The benchmark
supplies the current pad reaction of a separate passive sliding object driven
by the same fixture motion.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass, replace
from itertools import product
import json
import math
from pathlib import Path

import numpy as np

from Interaction.offline_braking_selector import FrozenTiltModel


DT = .002
CONTROL_PERIOD = .010
GRAVITY = 9.81
MASS = .17
PITCH_INERTIA = .00021515
PAD_HALF_HEIGHT = .018
PAD_BACK = -.040
TILT_MAX = math.radians(20)
TILT_SLEW = math.radians(180)
OPPOSITION_MAX = .607
MOMENT_MAX = .018
ACTUATOR_MOMENT_MAX = .032
COLLECTIVE_MAX = 2.35
FF_TIME_CONSTANT = .012
POST_CONTACT_S = .12
ONSET_THRESHOLD = .045
RELEASE_THRESHOLD = .025
SCORING_START_S = .06
HEIGHTS = (-.04, -.02, 0., .02, .04)
FIT_PATH = (Path(__file__).resolve().parents[2]
            / 'MMSys_2027/deploy_master_20261030_094151/pi-backup/calibration-files'
            / 'Interaction/attitude_response.json')


@dataclass(frozen=True)
class Push:
    speed_m_s: float
    duration_s: float
    speed_change: float = 0.


PUSHES = {
    'light': Push(.18, .16),
    'medium': Push(.30, .23),
    'strong': Push(.46, .31),
    'variable': Push(.32, .52, .45),
}


@dataclass(frozen=True)
class Fixture:
    pad_scale: float = 1.
    damping_ns_m: float = .90
    ramp_s: float = .045
    extra_contact_s: float = 0.
    scoring_start_s: float = SCORING_START_S
    speed_scale: float = 1.
    variation_scale: float = 1.


FIRM = Fixture()
COMPLIANT = Fixture(pad_scale=.22, damping_ns_m=2.5, ramp_s=.30, extra_contact_s=.52,
                    scoring_start_s=.20, speed_scale=.50, variation_scale=.35)


@dataclass(frozen=True)
class VirtualObject:
    # The same parameters as the impulse-stop mission's sliding model.
    mass_kg: float = .20
    friction_decel_m_s2: float = 1.30
    air_drag_kg_per_m: float = .50


REFERENCE_OBJECT = VirtualObject()


@dataclass(frozen=True)
class HandPreview:
    horizon_s: float
    gain: float
    window_s: float
    max_extra_n: float = .30
    fade_s: float = .04
    accel_weight: float = 1.
    recovery_s: float = 0.
    recovery_scale: float = 1.
    recovery_delay_s: float = 0.


@dataclass(frozen=True)
class Gains:
    proportional: float = 0.
    integral_s_inv: float = 0.
    derivative_s: float = 0.
    moment: float = 0.
    assist_max_n: float = 0.
    target_feedforward: float = 0.
    inner_wn: float = 0.
    pad_tracking_wn: float = 0.
    pad_accel_feedforward: float = 0.
    moment_lead_s: float = 0.


@dataclass(frozen=True)
class Case:
    push: str
    height_m: float
    seed: int
    touch: bool = True


@dataclass(frozen=True)
class FeedforwardSample:
    time_s: float
    contact: np.ndarray
    hand_pos: np.ndarray
    hand_speed: np.ndarray
    hand_acceleration: np.ndarray
    drone_pos: np.ndarray
    drone_speed: np.ndarray
    pitch: np.ndarray
    pitch_rate: np.ndarray
    push_height: np.ndarray
    tilt_cmd: np.ndarray
    reference: np.ndarray
    base_opposition: np.ndarray
    force: np.ndarray
    hand_moment: np.ndarray


def load_attitude(path, axis):
    fit = json.loads(path.read_text())['drones']['lb11']['accepted']
    if not fit['accepted'] or not fit['report']['usable']:
        raise ValueError('lb11 needs an accepted attitude-response fit')
    values = fit['report']['axes'][axis]
    return FrozenTiltModel(values['delay_s'], values['wn_rad_s'], values['zeta'],
                           values['gain'], 1., -math.radians(values['bias_deg'])), {
        'axis': axis, 'source_log': fit['source_log'], 'source_sha256': fit['source_sha256'],
    }


def hand_motion(time, speed, speed_change, ramp_s):
    ramp = np.clip(time / ramp_s, 0., 1.)
    phase = 2 * np.pi * 2.2 * np.maximum(time - ramp_s, 0.)
    position = speed * (ramp_s * ramp**3 * (1 - .5 * ramp) + np.maximum(time - ramp_s, 0.))
    velocity = speed * ramp**2 * (3 - 2 * ramp)
    position += speed * speed_change * (1 - np.cos(phase)) / (2 * np.pi * 2.2)
    velocity += speed * speed_change * np.sin(phase)
    return position, velocity


def compressive_load(compression, closing_speed, stiffness, damping):
    return np.where(compression > 0., np.maximum(0., stiffness * compression + damping * closing_speed), 0.)


def slider_step(position, speed, contact_force, dt, body=REFERENCE_OBJECT):
    air = body.air_drag_kg_per_m * speed**2
    friction_limit = body.mass_kg * body.friction_decel_m_s2
    # Coulomb friction holds the slider at zero below the friction limit and
    # cannot reverse its motion during a stopping step.
    drive_after_drag = contact_force - air
    friction = np.clip(drive_after_drag + (body.mass_kg / dt) * speed, 0., friction_limit)
    inertia = drive_after_drag - friction
    next_speed = np.maximum(0., speed + dt * inertia / body.mass_kg)
    return position + .5 * dt * (speed + next_speed), next_speed, inertia, friction, air


def virtual_contact_reference(hand_x, hand_v, inside, stiffness, damping, body=REFERENCE_OBJECT):
    """Apply the fixture to a passive 1-D object and return its reaction and force terms."""
    reference, inertia, friction, air = np.zeros((4, *hand_x.shape))
    position, speed = np.zeros((2, hand_x.shape[1]))
    for i in range(len(hand_x)):
        normal = compressive_load(hand_x[i] - position, hand_v[i] - speed, stiffness, damping)
        reference[i] = np.where(inside[i], normal, 0.)
        position, speed, inertia[i], friction[i], air[i] = slider_step(position, speed, reference[i], DT, body)
    return {
        'reference_n': reference, 'virtual_inertia_n': inertia,
        'virtual_friction_n': friction, 'virtual_air_drag_n': air,
    }


class HandForcePreview:
    """Causal virtual slider driven by observed hand motion, plus a short rollout."""

    def __init__(self, settings, fixture, case_count):
        self.settings = settings
        self.stiffness = 170. * fixture.pad_scale
        self.damping = fixture.damping_ns_m
        self.position, self.speed, self.recovery = np.zeros((3, case_count))
        self.first_contact_s = np.full(case_count, np.inf)
        self.previous = None

    def update(self, time_s, hand_pos, hand_speed, hand_acceleration, contact):
        settings = self.settings
        if self.previous is not None:
            past_pos, past_speed = self.previous
            force = compressive_load(.5 * (past_pos + hand_pos) - self.position,
                                     .5 * (past_speed + hand_speed) - self.speed, self.stiffness, self.damping)
            self.position, self.speed, *_ = slider_step(self.position, self.speed, force, CONTROL_PERIOD)
        self.previous = (hand_pos, hand_speed)
        self.first_contact_s = np.where(contact, np.minimum(self.first_contact_s, time_s), self.first_contact_s)
        age = time_s - self.first_contact_s
        weight = np.where(contact, np.clip((settings.window_s - age) / settings.fade_s, 0., 1.), 0.)
        now, ahead = np.zeros((2, len(hand_pos)))
        if np.any(weight):
            now, ahead = self.forecast(hand_pos, hand_speed, hand_acceleration)
        boost = weight * np.clip(settings.gain * (ahead - now), 0., settings.max_extra_n)
        if settings.recovery_s:
            # Remove the slow component to limit the change in delivered impulse.
            self.recovery += (-math.expm1(-CONTROL_PERIOD / settings.recovery_s)) * (boost - self.recovery)
            recovery_fade = np.clip((settings.window_s + .08 - age) / .08, 0., 1.)
            if settings.recovery_delay_s:
                recovery_fade *= np.clip((age - settings.recovery_delay_s) / settings.fade_s, 0., 1.)
            boost = np.where(contact, boost - settings.recovery_scale * recovery_fade * self.recovery, 0.)
        return boost, np.where(weight > 0., now, 0.), np.where(weight > 0., ahead, 0.)

    def forecast(self, hand_pos, hand_speed, hand_acceleration):
        settings = self.settings
        now = compressive_load(hand_pos - self.position, hand_speed - self.speed, self.stiffness, self.damping)
        # Extrapolate from the currently available samples. Neither the real
        # fixture's future trajectory nor the benchmark reference is consulted.
        acceleration = np.clip(settings.accel_weight * hand_acceleration, -1.5, 1.5)
        position, speed = self.position, self.speed
        forecast_pos, forecast_speed = hand_pos, np.maximum(0., hand_speed)
        for _ in range(round(settings.horizon_s / CONTROL_PERIOD)):
            force = compressive_load(forecast_pos - position, forecast_speed - speed, self.stiffness, self.damping)
            position, speed, *_ = slider_step(position, speed, force, CONTROL_PERIOD)
            next_speed = np.maximum(0., forecast_speed + CONTROL_PERIOD * acceleration)
            forecast_pos = forecast_pos + .5 * CONTROL_PERIOD * (forecast_speed + next_speed)
            forecast_speed = next_speed
        ahead = compressive_load(forecast_pos - position, forecast_speed - speed, self.stiffness, self.damping)
        return now, ahead


def pad_wrench(position, speed, tilt, rate, height, hand_x, hand_v, stiffness, damping):
    """Return signed sensor force, sensor pitch moment and vehicle CoM moment.

    The two load paths are at +/- PAD_HALF_HEIGHT from the nominal push
    height. The sensor origin is at that nominal height in the hand frame.
    Its +X axis points from the hand towards the airframe.
    """
    sine, cosine = np.sin(tilt), np.cos(tilt)
    force = np.zeros_like(position, dtype=float)
    com_moment = np.zeros_like(position, dtype=float)
    for edge in (-PAD_HALF_HEIGHT, PAD_HALF_HEIGHT):
        pad_z = height + edge
        lever = -PAD_BACK * sine + pad_z * cosine
        compression = hand_x - (position + PAD_BACK * (cosine - 1) + pad_z * sine)
        closing_speed = hand_v - (speed + lever * rate)
        load = .5 * compressive_load(compression, closing_speed, stiffness, damping)
        force += load
        com_moment += lever * load
    return -force, height * force - com_moment, com_moment


def simulate(cases, nominal, gains=None, *, fixture=FIRM, extra_load_cell_delay_s=0., hand_preview=None,
             feedforward_factory=None, feedforward_slew_deg_s=None, feedforward_slew_policy=None,
             use_contact_height=True):
    """Run paired cases, optionally hiding contact height and pad torque from control.

    A slew policy receives the current feedforward sample and requested angle
    change in radians, and supplies one angle-command rate limit in deg/s per case.
    """
    finish = max(p.duration_s for p in PUSHES.values()) + fixture.extra_contact_s + POST_CONTACT_S
    time = np.arange(round(finish / DT) + 1) * DT
    sample_every = round(CONTROL_PERIOD / DT)
    count = len(cases)
    height = np.array([case.height_m for case in cases])
    push = [PUSHES[case.push] for case in cases]
    speed = np.array([p.speed_m_s for p in push])
    duration = np.array([p.duration_s + fixture.extra_contact_s for p in push])
    speed_change = np.array([p.speed_change for p in push])
    duration = np.where([case.touch for case in cases], duration, 0.)
    duration = DT * np.rint(duration / DT)
    hand_x, hand_v = hand_motion(time[:, None], speed * fixture.speed_scale,
                                 speed_change * fixture.variation_scale, fixture.ramp_s)
    inside = time[:, None] < duration
    # The tracked fixture retracts. Its pose / velocity are available to the
    # kinematic controller with delay, while the phase flag stays in the plant.
    detach = np.rint(duration / DT).astype(int)
    hand_x = np.where(inside, hand_x, hand_x[detach, np.arange(count)]
                      - 1.3 * (time[:, None] - duration))
    hand_v = np.where(inside, hand_v, -1.3)

    # Each seed uses the same perturbations at all heights and in all arms.
    # Seed zero is a nominal example with latency but no measurement noise.
    seeds, case_seed = np.unique([case.seed for case in cases], return_inverse=True)
    rngs = [np.random.default_rng(int(seed)) for seed in seeds]
    perturb = np.array([r.uniform(-1., 1., 9) if seed else np.zeros(9)
                        for r, seed in zip(rngs, seeds)])[case_seed].T
    sensor_noise = np.stack([r.standard_normal((len(time), 8)) for r in rngs], axis=1)
    sensor_noise[:, seeds == 0, :] = 0.
    noise = sensor_noise[:, case_seed, :]
    wn, zeta, gain, extra_delay, inertia, stiffness, damping, sensor_lag, arm_error = perturb
    wn = nominal.wn_rad_s * (1. + .12 * wn)
    zeta = nominal.zeta * (1. + .17 * zeta)
    gain = nominal.command_gain * (1. + .10 * gain)
    stiffness = fixture.pad_scale * (170. + 40. * stiffness)
    damping = fixture.damping_ns_m * (1. + .30 * damping)
    inertia = PITCH_INERTIA * (1. + .25 * inertia)
    sensor_delay = np.rint((.014 + .010 * sensor_lag + extra_load_cell_delay_s) / DT).astype(int)
    input_delay = np.rint((nominal.delay_s + .008 * (1. + extra_delay)) / DT).astype(int)
    neutral = -nominal.projected_bias_rad / nominal.command_gain
    height_estimate = height + .005 * arm_error if use_contact_height else np.zeros(count)
    reference = virtual_contact_reference(hand_x, hand_v, inside, stiffness, damping)
    target = reference['reference_n']
    if hand_preview is not None and feedforward_factory is not None:
        raise ValueError('Select one feedforward controller per trial')
    if feedforward_slew_deg_s is not None and (
        feedforward_factory is None or not math.isfinite(feedforward_slew_deg_s) or feedforward_slew_deg_s <= 0.
    ):
        raise ValueError('An onset slew override requires a feedforward controller and a positive finite rate')
    if feedforward_slew_policy is not None and (
        feedforward_factory is None or feedforward_slew_deg_s is not None
    ):
        raise ValueError('A slew policy requires a feedforward controller and replaces the fixed onset override')
    if ((hand_preview is not None or (feedforward_factory is not None and use_contact_height))
            and (gains is None or not gains.pad_tracking_wn)):
        raise ValueError('Hand-force preview requires the pad-motion tracker')
    if feedforward_factory is not None and gains is None:
        raise ValueError('Feedforward requires force-control gains')
    preview = HandForcePreview(hand_preview, fixture, count) if hand_preview is not None else None
    feedforward = feedforward_factory(fixture, count) if feedforward_factory is not None else None

    position, velocity, tilt, rate = np.zeros((4, count))
    command = np.full(count, neutral)
    force_filtered, moment_filtered, force_rate, moment_rate, integrated, moment_applied = np.zeros((6, count))
    active_ticks = np.zeros(count, dtype=int)
    low_ticks = np.zeros(count, dtype=int)
    contact = np.zeros(count, dtype=bool)
    command_history = np.full((len(time), count), neutral)
    data = {field: np.zeros_like(target) for field in (
        'hand_force_n', 'hand_moment_nm', 'body_moment_nm', 'sample_force_n',
        'sample_moment_nm', 'counter_moment_nm', 'actuator_moment_nm', 'tilt_deg', 'pitch_rate_deg_s', 'command_tilt_deg',
        'opposition_n', 'actual_opposition_n', 'contact_active', 'limited',
    )}
    unmeasured = np.zeros(count)
    hand_pos = hand_speed = unmeasured
    previous_hand_speed, hand_acceleration, base_motor = np.zeros((3, count))
    if preview is not None:
        preview_boost, preview_now, preview_ahead = np.zeros((3, count))
        data.update({field: np.zeros_like(target) for field in
                     ('preview_opposition_n', 'preview_current_force_n', 'preview_forecast_force_n')})
    if feedforward is not None:
        data['actuator_feedforward_n'] = np.zeros_like(target)
    if feedforward_slew_policy is not None:
        data['slew_limit_deg_s'] = np.zeros_like(target)
    if feedforward_slew_deg_s is not None:
        first_contact_s = np.full(count, np.inf)
        onset_slew = math.radians(feedforward_slew_deg_s)
    act_frac = -math.expm1(-DT / FF_TIME_CONSTANT)
    case_indices = np.arange(count)
    for i in range(len(time)):
        sensor_force, sensor_moment, body_moment = pad_wrench(
            position, velocity, tilt, rate, height, hand_x[i], hand_v[i], stiffness, damping)
        force = np.where(inside[i], -sensor_force, 0.)
        sensor_moment = np.where(inside[i], sensor_moment, 0.)
        body_moment = np.where(inside[i], body_moment, 0.)
        data['hand_force_n'][i] = force
        data['hand_moment_nm'][i] = sensor_moment
        data['body_moment_nm'][i] = body_moment

        if i % sample_every == 0:
            source = np.maximum(0, i - sensor_delay)
            measured_force = data['hand_force_n'][source, case_indices] + .014 * noise[i, :, 0]
            measured_moment = data['hand_moment_nm'][source, case_indices] + .00030 * noise[i, :, 1]
            previous_force = force_filtered.copy()
            previous_moment = moment_filtered.copy()
            force_filtered += .54 * (measured_force - force_filtered)
            moment_filtered += .54 * (measured_moment - moment_filtered)
            force_rate += .45 * ((force_filtered - previous_force) / CONTROL_PERIOD - force_rate)
            moment_rate += .45 * ((moment_filtered - previous_moment) / CONTROL_PERIOD - moment_rate)
            active_ticks = np.where(force_filtered >= ONSET_THRESHOLD, active_ticks + 1, 0)
            low_ticks = np.where(force_filtered <= RELEASE_THRESHOLD, low_ticks + 1, 0)
            if gains is not None and gains.pad_tracking_wn:
                # Delayed, independently measured pad motion gives the closing
                # velocity even as force falls towards zero. It can retain an
                # established contact through brief unloading. Only the force
                # sensor can arm it from idle.
                tracker = max(0, i - round(.008 / DT))
                hand_pos = hand_x[tracker] + .008 * hand_v[tracker] + .0005 * noise[i, :, 4]
                hand_speed = hand_v[tracker] + .012 * noise[i, :, 5]
                hand_acceleration += .30 * ((hand_speed - previous_hand_speed) / CONTROL_PERIOD
                                            - hand_acceleration)
                previous_hand_speed = hand_speed
                lever = -PAD_BACK * np.sin(tilt) + height_estimate * np.cos(tilt)
                drone_pos = (position + PAD_BACK * (np.cos(tilt) - 1.)
                             + height_estimate * np.sin(tilt) + .001 * noise[i, :, 2])
                drone_speed = velocity + lever * rate + .010 * noise[i, :, 3]
                pad_nearby = (hand_pos - drone_pos > -.040) & (hand_speed > .025)
                contact = ((active_ticks >= 2) | (contact & ((low_ticks < 2) | pad_nearby))) & (hand_speed > -.20)
            else:
                contact = (contact | (active_ticks >= 2)) & (low_ticks < 2)

            if gains is None:
                # Ports along-axis mission values. All arms share contact gating.
                sensed_x = np.maximum(0., position + .002 * noise[i, :, 2])
                sensed_v = np.maximum(0., velocity + .020 * noise[i, :, 3])
                requested = .04 + .30 * sensed_x + .15 * sensed_v
                assist = 0.
                requested_moment = np.zeros(count)
            else:
                error = target[i] - force_filtered
                trial_integral = integrated + gains.integral_s_inv * CONTROL_PERIOD * error
                force_pd = (gains.target_feedforward * target[i] + gains.proportional * error
                            - gains.derivative_s * force_rate)
                if gains.pad_tracking_wn:
                    target_compression = target[i] / (170. * fixture.pad_scale)
                    compression_error = hand_pos - drone_pos - target_compression
                    w = gains.pad_tracking_wn
                    relative_speed = hand_speed - drone_speed
                    desired_acceleration = (gains.pad_accel_feedforward * hand_acceleration
                                            + w**2 * compression_error + 1.8 * w * relative_speed)
                    force_pd -= MASS * desired_acceleration
                if preview is not None:
                    preview_boost, preview_now, preview_ahead = preview.update(
                        time[i], hand_pos, hand_speed, hand_acceleration, contact)
                    force_pd += preview_boost
                if feedforward is not None:
                    feedforward_sample = FeedforwardSample(
                        time_s=time[i], contact=contact, hand_pos=hand_pos, hand_speed=hand_speed,
                        hand_acceleration=hand_acceleration,
                        drone_pos=position + .001 * noise[i, :, 2],
                        drone_speed=velocity + .010 * noise[i, :, 3],
                        pitch=tilt + math.radians(.15) * noise[i, :, 6],
                        pitch_rate=rate + math.radians(1.2) * noise[i, :, 7],
                        push_height=height_estimate, tilt_cmd=command - neutral, reference=target[i],
                        base_opposition=force_pd + trial_integral, force=force_filtered,
                        hand_moment=moment_filtered if use_contact_height else unmeasured,
                    )
                    correction = np.asarray(feedforward.update(feedforward_sample))
                    if correction.shape != (count,) or not np.all(np.isfinite(correction)):
                        raise ValueError('Invalid actuator feedforward correction')
                    correction = np.where(contact, correction, 0.)
                    force_pd += correction
                # Conditional integration prevents the outer loop winding up at a tilt limit.
                unsaturated = force_pd + trial_integral
                drives_out = ((unsaturated > OPPOSITION_MAX) & (error > 0.)) | (
                    (unsaturated < -gains.assist_max_n) & (error < 0.))
                integrated = np.where(contact, np.where(drives_out, integrated, trial_integral), 0.)
                requested = force_pd + integrated
                assist = gains.assist_max_n
                # Transform the sensor wrench to vehicle CoM and reverse the action/reaction sign.
                requested_moment = unmeasured
                if use_contact_height and gains.moment:
                    sensed_body_moment = height_estimate * force_filtered - moment_filtered
                    moment_slope = height_estimate * force_rate - moment_rate
                    predicted_moment = sensed_body_moment + gains.moment_lead_s * moment_slope
                    requested_moment = np.clip(-gains.moment * predicted_moment, -MOMENT_MAX, MOMENT_MAX)

            opposition = np.where(contact, np.clip(requested, -assist, OPPOSITION_MAX), 0.)
            limited = contact & ((requested < -assist) | (requested > OPPOSITION_MAX))
            moment_command = np.where(contact, requested_moment, 0.)
            desired = np.arctan(-opposition / (MASS * GRAVITY)) + neutral
            desired = np.clip(desired, -TILT_MAX, TILT_MAX)
            slew = TILT_SLEW
            if feedforward_slew_deg_s is not None:
                first_contact_s = np.where(contact, np.minimum(first_contact_s, time[i]), first_contact_s)
                first_140_ms = contact & (time[i] - first_contact_s < .14 - 1e-12)
                slew_active = getattr(feedforward, 'slew_active', True)
                slew = np.where(first_140_ms & slew_active, onset_slew, TILT_SLEW)
            if feedforward_slew_policy is not None:
                limit_deg_s = np.asarray(feedforward_slew_policy(feedforward_sample, desired - command))
                if limit_deg_s.shape != (count,) or not np.isfinite(limit_deg_s).all() or np.any(limit_deg_s <= 0.):
                    raise ValueError('A slew policy must return one positive finite rate (deg/s) per trial')
                slew = np.where(contact, np.deg2rad(limit_deg_s), TILT_SLEW)
            command += np.clip(desired - command, -slew * CONTROL_PERIOD, slew * CONTROL_PERIOD)
        command_history[i] = command
        delay_index = i - input_delay
        delayed = np.where(delay_index >= 0, command_history[np.maximum(0, delay_index), case_indices], neutral)
        if gains is not None and gains.inner_wn:
            # A simulated onboard attitude loop drives the same bounded torque
            # channel as the contact compensation. It runs at the plant tick.
            sensed_tilt = tilt + math.radians(.15) * noise[i, :, 6]
            sensed_rate = rate + math.radians(1.2) * noise[i, :, 7]
            base_request = PITCH_INERTIA * (gains.inner_wn**2 * (command - neutral - sensed_tilt)
                                            - 1.9 * gains.inner_wn * sensed_rate)
            base_motor += act_frac * (np.clip(base_request, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX)
                                     - base_motor)
            base_moment = base_motor
        else:
            base_moment = inertia * (wn**2 * (gain * delayed + nominal.projected_bias_rad - tilt)
                                     - 2. * zeta * wn * rate)
        moment_applied += act_frac * (moment_command - moment_applied)
        actuator_moment = np.clip(base_moment + moment_applied, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX)
        effective_counter_moment = actuator_moment - np.clip(base_moment, -ACTUATOR_MOMENT_MAX, ACTUATOR_MOMENT_MAX)

        data['sample_force_n'][i] = measured_force
        data['sample_moment_nm'][i] = measured_moment
        data['counter_moment_nm'][i] = effective_counter_moment
        data['actuator_moment_nm'][i] = actuator_moment
        data['tilt_deg'][i] = np.degrees(tilt)
        data['pitch_rate_deg_s'][i] = np.degrees(rate)
        data['command_tilt_deg'][i] = np.degrees(command)
        data['opposition_n'][i] = opposition
        data['contact_active'][i] = contact
        data['limited'][i] = limited
        if preview is not None:
            data['preview_opposition_n'][i] = preview_boost
            data['preview_current_force_n'][i] = preview_now
            data['preview_forecast_force_n'][i] = preview_ahead
        if feedforward is not None:
            data['actuator_feedforward_n'][i] = correction
        if feedforward_slew_policy is not None:
            data['slew_limit_deg_s'][i] = np.rad2deg(slew)

        alpha = (actuator_moment + body_moment) / inertia
        tilt_midpoint = tilt + .5 * DT * rate
        collective = np.minimum(COLLECTIVE_MAX, MASS * GRAVITY / np.maximum(.05, np.cos(tilt_midpoint)))
        data['actual_opposition_n'][i] = -collective * np.sin(tilt_midpoint)
        acceleration = (collective * np.sin(tilt_midpoint) + force) / MASS - .12 * velocity
        position += DT * (velocity + .5 * DT * acceleration)
        tilt += DT * (rate + .5 * DT * alpha)
        velocity += DT * acceleration
        rate += DT * alpha

    data.update(reference, time_s=time, release_s=duration)
    if not all(np.isfinite(values).all() for values in data.values()):
        raise ValueError('Non-finite contact simulation')
    return data


def metrics(cases, data, *, fixture=FIRM):
    rows = []
    time = data['time_s']
    for index, case in enumerate(cases):
        release = data['release_s'][index]
        active = time < release
        force = data['hand_force_n'][:, index]
        reference = data['reference_n'][:, index]
        scored = active & (time >= fixture.scoring_start_s) & (reference >= RELEASE_THRESHOLD)
        error = force - reference
        moment = data['hand_moment_nm'][:, index]
        body = data['body_moment_nm'][:, index]
        residual = body + data['counter_moment_nm'][:, index]
        tilt = np.abs(data['tilt_deg'][time < release + POST_CONTACT_S, index])
        enabled = data['contact_active'][:, index].astype(bool)
        late = time[enabled & ~active]
        row = asdict(case)
        row.update(
            force_rmse_n=float(np.sqrt(np.mean(error[scored]**2))),
            full_push_rmse_n=float(np.sqrt(np.mean(error[active]**2))),
            force_overshoot_n=float(max(0., np.max(error[active]))),
            force_bias_n=float(np.mean(error[scored])),
            mean_force_n=float(np.mean(force[scored])),
            mean_reference_n=float(np.mean(reference[scored])),
            hand_peak_mnm=float(1000 * np.max(np.abs(moment[active]))),
            body_peak_mnm=float(1000 * np.max(np.abs(body[active]))),
            residual_peak_mnm=float(1000 * np.max(np.abs(residual[active]))),
            peak_tilt_deg=float(np.max(tilt)),
            beyond_altitude_support=bool(np.any(tilt > math.degrees(math.acos(MASS * GRAVITY / COLLECTIVE_MAX)))),
            limited_fraction=float(np.mean(data['limited'][scored, index])),
            in_force_band_fraction=float(np.mean(np.abs(error[scored]) <= .06)),
            unloaded_fraction=float(np.mean(force[scored] < RELEASE_THRESHOLD)),
            disengage_ms=float(1000 * (late[-1] + DT - release)) if len(late) else 0.,
        )
        rows.append(row)
    return rows


def score(rows):
    # Force tracking gets the largest weight. Record torque and tilt separately
    # so a low score cannot be mistaken for uniformly better wrench control.
    result = {}
    for name in ('force_rmse_n', 'full_push_rmse_n', 'force_overshoot_n', 'hand_peak_mnm',
                 'body_peak_mnm', 'residual_peak_mnm', 'peak_tilt_deg', 'limited_fraction',
                 'unloaded_fraction', 'disengage_ms'):
        result[name + '_p95'] = float(np.percentile([row[name] for row in rows], 95))
    result['in_force_band_median_fraction'] = float(np.median([row['in_force_band_fraction'] for row in rows]))
    result['beyond_altitude_support_count'] = sum(row['beyond_altitude_support'] for row in rows)
    result['objective'] = (result['force_rmse_n_p95'] + .20 * result['force_overshoot_n_p95']
                           + .002 * result['hand_peak_mnm_p95']
                           + .0015 * result['residual_peak_mnm_p95']
                           + .08 * result['unloaded_fraction_p95']
                           + 2. * result['beyond_altitude_support_count'] / len(rows))
    return result


def save_csv(path, rows):
    with path.open('w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def tune(cases, fit):
    ledger = []

    def sweep(stage, candidates, fixture=FIRM):
        ranked = []
        for gains in candidates:
            data = simulate(cases, fit, gains, fixture=fixture)
            rows = metrics(cases, data, fixture=fixture)
            trial_score = score(rows)
            objective = trial_score['objective'] + .10 * (1. - trial_score['in_force_band_median_fraction'])
            row = {'stage': stage, 'fixture': 'firm' if fixture is FIRM else 'compliant',
                   **asdict(gains), **trial_score, 'selection_score': objective}
            ledger.append(row)
            ranked.append((objective, gains))
        return min(ranked, key=lambda pair: pair[0])[1]

    pi = sweep('force_pi', (Gains(kp, ki) for kp, ki in product((.5, 1.5, 3., 5.), (0., 3., 8., 16.))))
    moment = sweep('force_pi_and_moment', (replace(pi, moment=k) for k in (0., .35, .65, 1., 1.25)))
    feedback = sweep('force_pid_and_moment', (
        replace(moment, proportional=kp, integral_s_inv=ki, derivative_s=kd, target_feedforward=ff)
        for kp, ki, kd, ff in product((1.5, 3., 5.), (0., 8.), (0., .05), (0., 1.))))
    assisted = sweep('bidirectional', (
        replace(feedback, proportional=kp, integral_s_inv=ki, derivative_s=kd, target_feedforward=ff,
                assist_max_n=.45)
        for kp, ki, kd, ff in product((1.5, 3., 5.), (0., 8.), (0., .05), (0., 1.))))
    fast = sweep('firm_onboard_attitude', (
        replace(assisted, proportional=kp, integral_s_inv=ki, derivative_s=kd, target_feedforward=ff,
                inner_wn=wn, moment=k_m)
        for kp, ki, kd, ff, wn, k_m in product((.35, 1.5), (0., 5.), (0., .04), (1.,),
                                               (30., 50.), (.65, 1.))))
    firm = sweep('firm_pad_tracking', (fast, *(
        replace(fast, proportional=kp, pad_tracking_wn=w, pad_accel_feedforward=accel,
                moment=k_m, assist_max_n=.60)
        for kp, w, accel, k_m in product((0., .35), (3., 6., 10.), (0., 1.), (.65, 1.)))))
    compliant = sweep('compliant_pad_tracking', (
        Gains(kp, 1., kd, 1., .60, 1., wn, w, accel)
        for kp, kd, wn, w, accel in product((0., .4), (0., .03), (30., 50.), (3., 6.), (0., 1.))),
        COMPLIANT)
    compliant = sweep('compliant_refinement', (compliant, *(
        replace(compliant, integral_s_inv=ki, moment=k_m, target_feedforward=ff,
                pad_accel_feedforward=accel)
        for ki, k_m, ff, accel in product((0., .6, 1.5), (.65, 1., 1.2), (.9, 1.), (.7, 1.)))),
        COMPLIANT)
    compliant = sweep('moment_latency_compensation', (compliant, *(
        replace(compliant, moment=k_m, moment_lead_s=lead, pad_tracking_wn=w,
                pad_accel_feedforward=accel)
        for k_m, lead, w, accel in product((.50, .75, 1.), (0., .020, .040), (2., 3.), (.65, .90)))),
        COMPLIANT)
    compliant_untethered = sweep('compliant_load_cell_only', (
        replace(compliant, proportional=kp, derivative_s=kd, integral_s_inv=ki, target_feedforward=ff,
                pad_tracking_wn=0., pad_accel_feedforward=0.)
        for kp, kd, ki, ff in product((0., .4, 1.), (0., .03), (0., 1.5), (.8, 1.))), COMPLIANT)

    def comparison(gains):
        return {'impedance': None, 'force_pi': pi, 'force_pi_and_moment': moment,
                'opposing_only': feedback, 'bidirectional': assisted, 'onboard_attitude': fast,
                'coordinated': gains, 'coordinated_without_moment': replace(gains, moment=0.),
                'coordinated_without_tracker': replace(gains, pad_tracking_wn=0., pad_accel_feedforward=0.),
                'coordinated_opposing_only': replace(gains, assist_max_n=0.)}

    return {'firm': comparison(firm),
            'compliant': {**comparison(compliant), 'load_cell_only': compliant_untethered}}, ledger


def make_cases(seeds):
    return [Case(push, height, seed) for push, height, seed in product(PUSHES, HEIGHTS, seeds)]


def compare_supported(base, candidate):
    pairs = [(a, b) for a, b in zip(base, candidate)
             if not a['beyond_altitude_support'] and not b['beyond_altitude_support']]
    result = {'paired_count': len(pairs)}
    if pairs:
        result['force_rmse_p95_n'] = {
            key: float(np.percentile([r['force_rmse_n'] for r in results], 95))
            for key, results in zip(('impedance', 'coordinated'), zip(*pairs))
        }
    return result


def make_plot(output, summary, traces, *, fixture_name):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {'impedance': '#758192', 'load_cell_only': '#b55132', 'opposing_only': '#b55132',
              'coordinated': '#106bc0', 'coordinated_without_moment': '#8e62aa'}
    labels = {'impedance': 'Current impedance', 'opposing_only': 'Opposing thrust only',
              'load_cell_only': 'Load-cell feedback', 'coordinated': 'Coordinated feedback',
              'coordinated_without_moment': 'Moment compensation off'}
    third = 'load_cell_only' if fixture_name == 'compliant' else 'opposing_only'
    plotted = ('impedance', third, 'coordinated', 'coordinated_without_moment')
    fig, axes = plt.subplots(3, 2, figsize=(11, 9.1), layout='constrained')
    reference = traces['impedance']
    time = reference['time_s'] * 1000
    release = float(reference['release_s'][0]) * 1000
    force, components, hand_moment, errors, body_moment, band = axes.ravel()
    ref = np.where(time < release, reference['reference_n'][:, 0], np.nan)
    for ax in (force, components):
        ax.plot(time, ref, '--', color='#242d38', lw=1.6, label='Passive virtual object')
    for name in plotted:
        trace = traces[name]
        color = colors[name]
        force.plot(time, trace['hand_force_n'][:, 0], color=color, lw=1.6, label=labels[name])
        hand_moment.plot(time, 1000. * trace['hand_moment_nm'][:, 0], color=color, lw=1.6)
        values = (trace['body_moment_nm'][:, 0] + trace['counter_moment_nm'][:, 0]) * 1000.
        body_moment.plot(time, values, color=color, lw=1.6)
    for key, label, color in (
        ('virtual_inertia_n', 'Virtual mass', '#148071'),
        ('virtual_friction_n', 'Friction', '#ac542a'),
        ('virtual_air_drag_n', 'Air resistance', '#9163a4'),
    ):
        components.plot(time, np.where(time < release, reference[key][:, 0], np.nan),
                        lw=1.5, color=color, label=label)
    for ax in (force, components, hand_moment, body_moment):
        ax.axvline(release, color='#9ba4ae', lw=1., ls=':')
        ax.set_xlim(0, release + 85)
        ax.set_xlabel('Time from push onset (ms)')
    force.set(title='Reaction force at a +20 mm push height', ylabel='Hand reaction force (N)')
    force_top = max(np.nanmax(ref), *(np.max(traces[k]['hand_force_n']) for k in plotted))
    force.set_ylim(-.025 * force_top, 1.24 * force_top)
    force.legend(frameon=False, fontsize=8, loc='upper right')
    hand_moment.set(title='Moment at the hand-side sensor', ylabel='Moment (mN·m)')
    body_moment.set(title='Residual contact moment at the vehicle CoM', ylabel='Moment (mN·m)')
    components.set(title='Force components of the virtual object', ylabel='Force contribution (N)')
    components.legend(frameon=False, loc='best', fontsize=8)
    x = np.arange(len(plotted))
    errors.bar(x - .17, [summary[k]['force_rmse_n_p95'] for k in plotted], .34, color='#126fab', label='Tracking RMSE')
    errors.bar(x + .17, [summary[k]['force_overshoot_n_p95'] for k in plotted], .34, color='#9bb6cc', label='Overshoot')
    ticks = ['Current\nimpedance', 'Load-cell\nfeedback' if third == 'load_cell_only' else 'Opposing\nonly',
             'Coordinated\nfeedback', 'Moment comp.\noff']
    errors.set(title='95th-percentile error per push', ylabel='Force (N)', xticks=x, xticklabels=ticks)
    errors.legend(frameon=False, fontsize=8)
    band.bar(x, [100. * summary[k]['in_force_band_median_fraction'] for k in plotted],
             .55, color=[colors[k] for k in plotted])
    band.set(title='Median loaded time within ±0.06 N of the reference', ylabel='Share of loaded time (%)',
             xticks=x, xticklabels=ticks, ylim=(0, 100))
    for ax in axes.ravel():
        ax.spines[['top', 'right']].set_visible(False)
        ax.grid(axis='y', alpha=.22)
        ax.set_axisbelow(True)
    regime = 'Compliant, slower push' if fixture_name == 'compliant' else 'Firm, fast push'
    fig.suptitle(f'Push-phase force feedback in simulation • {regime}', fontsize=16, fontweight='semibold')
    for ext in ('png', 'pdf'):
        fig.savefig(output / f'{fixture_name}_contact_feedback.{ext}', dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--fit', type=Path, default=FIT_PATH)
    parser.add_argument('--axis', choices=('pitch', 'roll'), default='pitch')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    fit, source = load_attitude(args.fit, args.axis)
    tune_seeds, test_seeds = range(180, 188), range(500, 524)
    comparisons, ledger = tune(make_cases(tune_seeds), fit)
    print(f'Tested {len(ledger)} gain combinations on tuning cases', flush=True)
    save_csv(args.output / 'tuning.csv', ledger)
    holdout = make_cases(test_seeds)
    nominal = [Case('variable', .02, 0)]
    no_contact = [Case('light', 0., seed, touch=False) for seed in test_seeds]
    summary, rows, example_rows = {}, [], []
    for fixture_name, fixture in (('firm', FIRM), ('compliant', COMPLIANT)):
        methods, traces, results_by_method = {}, {}, {}
        for name, gains in comparisons[fixture_name].items():
            results = metrics(holdout, simulate(holdout, fit, gains, fixture=fixture), fixture=fixture)
            results_by_method[name] = results
            rows.extend({'fixture': fixture_name, 'method': name, **row} for row in results)
            no_touch_data = simulate(no_contact, fit, gains, fixture=fixture)
            methods[name] = {
                **score(results),
                'false_activation_count': int(np.count_nonzero(no_touch_data['contact_active'].any(axis=0))),
                'gains': asdict(gains) if gains else None,
            }
            trace = traces[name] = simulate(nominal, fit, gains, fixture=fixture)
            for i, stamp in enumerate(trace['time_s']):
                example_rows.append({'fixture': fixture_name, 'method': name, 'time_s': stamp,
                                     **{field: values[i, 0] for field, values in trace.items() if values.ndim == 2}})
        delay_checks = {}
        for delay_ms in (15, 30):
            data = simulate(holdout, fit, comparisons[fixture_name]['coordinated'], fixture=fixture,
                            extra_load_cell_delay_s=delay_ms / 1000.)
            delay_checks[str(delay_ms)] = score(metrics(holdout, data, fixture=fixture))
        summary[fixture_name] = {
            'fixture': asdict(fixture), 'methods': methods,
            'comparison_within_altitude_support': compare_supported(results_by_method['impedance'],
                                                                     results_by_method['coordinated']),
            'added_load_cell_delay_ms': delay_checks,
        }
        make_plot(args.output, methods, traces, fixture_name=fixture_name)
    save_csv(args.output / 'held_out_trials.csv', rows)
    save_csv(args.output / 'example_trace.csv', example_rows)
    document = {
        'attitude_fit': {**source, **asdict(fit)}, 'tuning_count': len(ledger),
        'tuning_seeds': list(tune_seeds), 'held_out_seeds': list(test_seeds),
        'tuning_cases_per_fixture': len(make_cases(tune_seeds)), 'held_out_cases_per_method_per_fixture': len(holdout),
        'no_contact_cases_per_method_per_fixture': len(no_contact),
        'pad_heights_m': HEIGHTS, 'pushes': {key: asdict(value) for key, value in PUSHES.items()},
        'virtual_reference': {
            **asdict(REFERENCE_OBJECT),
            'sliding_friction_n': REFERENCE_OBJECT.mass_kg * REFERENCE_OBJECT.friction_decel_m_s2,
            'contact': 'The same realized fixture motion and pad compliance act on a passive slider.',
            'controller_input': 'The benchmark reference value at the current timestamp, without future samples.',
        },
        'tracking_window': 'From each fixture scoring start until withdrawal, while reference force is at least 0.025 N.',
        'actuator_model': {'mass_kg': MASS, 'nominal_pitch_inertia_kg_m2': PITCH_INERTIA,
                           'command_tilt_limit_deg': math.degrees(TILT_MAX), 'collective_limit_n': COLLECTIVE_MAX,
                           'pitch_moment_limit_nm': ACTUATOR_MOMENT_MAX, 'compensation_limit_nm': MOMENT_MAX},
        'instrumentation': {'control_period_s': CONTROL_PERIOD, 'load_cell_delay_range_s': [.004, .024],
                            'load_cell_force_noise_std_n': .014, 'load_cell_moment_noise_std_nm': .00030,
                            'fixture_tracking_delay_s': .008, 'push_height_error_range_m': [-.005, .005]},
        'fixtures': summary,
    }
    (args.output / 'summary.json').write_text(json.dumps(document, indent=2) + '\n')
    print(f'Wrote held-out results for {len(holdout)} cases per method per fixture to {args.output}')


if __name__ == '__main__':
    main()
