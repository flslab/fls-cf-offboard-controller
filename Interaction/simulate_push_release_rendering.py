#!/usr/bin/env python3
"""Offline 2-D force-rendering and fixed-endpoint S-curve experiment.

The plant uses archived per-axis attitude fits and assumes ideal altitude hold.
Contact is a simulated unilateral spring/damper driven by a moving fixture.
The stock branch ports the current velocity reference and compensation equations;
the target branch uses the same compensation with a fixed-position septic.
No vehicle or firmware runtime is accessed.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial

G = 9.81
MASS = 0.170
DT = 0.01
PUSH_END = 0.80
MAX_ANGLE = math.atan(4 / G)
MAX_SLEW = math.radians(160)
MAX_ACCEL = 3.6
MAX_JERK = 22.0
DISTANCE_CEILING = .65
POSE_ERROR = 0.03
STOP_SPEED = 0.05
STOP_ACCEL = 0.30
STOP_DWELL = 0.12
DIRECT, RETIMED, FALLBACK = "requested", "retimed", "fallback_distance"
FIT_PATH = (Path(__file__).resolve().parents[2]
            / "MMSys_2027/deploy_master_20261030_094151/pi-backup/calibration-files"
            / "Interaction/attitude_response.json")
ARCHIVED_RELEASES = Path(__file__).resolve().parents[1] / "outputs/nov5_evaluation_sim/inputs"


def unit(angle_deg):
    angle = math.radians(angle_deg)
    return np.array([math.cos(angle), math.sin(angle)])


def normal(axis):
    return np.array([-axis[1], axis[0]])


def limit(vector, magnitude):
    norm = np.linalg.norm(vector)
    return vector * (magnitude / norm) if norm > magnitude else vector


@dataclass(frozen=True)
class Fit:
    delay: float
    wn: float
    damping: float
    gain: float
    bias: float

    @property
    def drag(self):
        return 2 * self.damping * self.wn

    @property
    def stiffness(self):
        return self.wn ** 2


def load_fits(path):
    stored = json.loads(path.read_text())["drones"]["lb11"]["accepted"]
    assert stored["accepted"] and stored["report"]["usable"]
    fits = []
    for name in ("pitch", "roll"):
        axis = stored["report"]["axes"][name]
        # The simulated coordinates are positive along horizontal thrust.
        fits.append(Fit(axis["delay_s"], axis["wn_rad_s"], axis["zeta"],
                        axis["gain"], -math.radians(axis["bias_deg"])))
    return tuple(fits), {"source_log": stored["source_log"],
                          "source_sha256": stored["source_sha256"]}


@dataclass(frozen=True)
class Noise:
    position: float
    velocity: float
    accel: float
    tilt_deg: float
    rate_deg_s: float
    sensor_age: float
    extra_delay: float
    release_lag: float
    model_error: float
    axis_error_deg: float


CASES = {
    "clean": Noise(0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
    "noise_only": Noise(.003, .025, .35, .20, 2.0, 0, 0, 0, 0, 0),
    "stress": Noise(.005, .040, .65, .35, 3.0, .030, .025, .060, .15, 4),
}
LATE_TRIGGER = replace(CASES["stress"], release_lag=.40)


class PlanarPlant:
    """Midpoint tilt dynamics and nonlinear translation with causal delay.

    Fractional command delays use the within-step average of the held input.
    """

    def __init__(self, nominal, noise, seed, initial_velocity=(0., 0.),
                 initial_tilt=(0., 0.), initial_rate=(0., 0.), initial_command=(0., 0.)):
        rng = np.random.default_rng(seed)
        self.noise = noise
        self.fits = tuple(
            Fit(fit.delay + noise.extra_delay * rng.uniform(.4, 1.),
                fit.wn * (1 + noise.model_error * rng.uniform(-1, 1)),
                fit.damping * (1 + noise.model_error * rng.uniform(-1, 1)),
                fit.gain * (1 + noise.model_error * rng.uniform(-1, 1)),
                fit.bias + math.radians(3 * noise.model_error * rng.uniform(-1, 1)))
            for fit in nominal
        )
        self.disturbance = noise.model_error * rng.uniform(-.5, .5, 2)
        self.accel_bias = noise.model_error * rng.uniform(-1., 1., 2)
        self.measurement_bias = noise.model_error * rng.uniform(-.08, .08, (2, 2))
        self.contact_noise = rng.standard_normal(650)
        self.axis_error = noise.axis_error_deg * rng.choice([-1, 1])
        self.release_lag = round(noise.release_lag * rng.uniform(.5, 1.) / DT) * DT
        # Each method receives identical noise draws for the same seed and tick.
        self.draws = rng.standard_normal((650, 5, 2))
        self.states = [np.array([[0., 0.], initial_velocity, initial_tilt, initial_rate])]
        self.initial_command = np.asarray(initial_command)
        self.sent = []
        self.acceleration = G * np.tan(self.states[0][2]) + self.disturbance
        self.last_measurement = None
        self.filtered = None

    def past_command(self, index, axis):
        return self.sent[index][axis] if index >= 0 else self.initial_command[axis]

    def step(self, command, parallel_force=0., cross_fraction=0., axis=None):
        self.sent.append(command.copy())
        index = len(self.sent) - 1
        p, v, theta, omega = self.states[-1]
        midpoint = np.empty(2)
        next_theta = np.empty(2)
        next_rate = np.empty(2)
        for i, fit in enumerate(self.fits):
            delayed_index = index - fit.delay / DT
            earlier = math.floor(delayed_index)
            fraction = delayed_index - earlier
            target = self.past_command(earlier, i)
            if fraction:
                target += fraction * (self.past_command(earlier + 1, i) - target)
            command_angle = fit.gain * target + fit.bias
            rate_dot = fit.stiffness * (command_angle - theta[i]) - fit.drag * omega[i]
            midpoint[i] = theta[i] + .5 * DT * omega[i]
            mid_rate = omega[i] + .5 * DT * rate_dot
            next_theta[i] = theta[i] + DT * mid_rate
            next_rate[i] = omega[i] + DT * (
                fit.stiffness * (command_angle - midpoint[i]) - fit.drag * mid_rate)
        external = 0. if axis is None else parallel_force * (axis + cross_fraction * normal(axis))
        self.acceleration = G * np.tan(midpoint) + external / MASS + self.disturbance - .12 * v
        self.states.append(np.array([p + DT * v + .5 * DT**2 * self.acceleration,
                                     v + DT * self.acceleration, next_theta, next_rate]))

    def measure(self):
        index = len(self.sent)
        if self.last_measurement == index:
            return self.filtered
        noise = self.noise
        pos_n, vel_n, tilt_n, rate_n, accel_n = self.draws[index]
        age = round(noise.sensor_age / DT)
        source = max(0, index - age)
        p, v = self.states[source][:2]
        theta, omega = self.states[-1][2:]
        theta = theta + math.radians(noise.tilt_deg) * tilt_n
        omega = omega + math.radians(noise.rate_deg_s) * rate_n
        p = p + noise.position * pos_n + self.measurement_bias[0]
        v = v + noise.velocity * vel_n + self.measurement_bias[1]
        age_s = (index - source) * DT
        # A simple timestamp correction with current tilt; no contact-force truth.
        motion_a = G * np.tan(theta)
        p = p + v * age_s + .5 * motion_a * age_s**2
        v = v + motion_a * age_s
        imu = self.acceleration + self.accel_bias + noise.accel * accel_n
        bound = np.array([p, v, theta, omega])
        if self.filtered is not None and noise.velocity:
            old_p, old_v, old_theta, old_rate = self.filtered[0]
            predicted = np.array([old_p + DT * old_v, old_v + DT * imu,
                                  old_theta + DT * old_rate, old_rate])
            weight = np.array([.45, .26, .52, .52])[:, None]
            bound = predicted + weight * (bound - predicted)
        self.filtered = bound, imu
        self.last_measurement = index
        return self.filtered


class PushController:
    def __init__(self, mode, axis, hold_cross):
        self.mode = mode
        self.axis = axis
        self.side = normal(axis)
        self.hold_cross = hold_cross
        self.accel_filtered = 0.
        self.load_filtered = 0.
        self.force = 0.
        self.command = np.zeros(2)

    def step(self, measured, imu, sensed_force):
        p, v = measured[:2]
        x = self.axis @ p
        speed = self.axis @ v
        accel = self.axis @ imu
        self.accel_filtered += (1 - math.exp(-2 * math.pi * 5 * DT)) * (
            accel - self.accel_filtered)
        if self.mode == "ZT":
            target = 0.
        elif self.mode == "constant_low":
            target = .08
        elif self.mode in ("constant", "constant_with_feedback"):
            target = .16
        elif self.mode == "viscous":
            target = .40 * speed
        else:
            target = .85 * x + .25 * speed
            if self.mode in ("inertia_filtered", "inertia_raw"):
                target += .06 * (accel if self.mode == "inertia_raw" else self.accel_filtered)
        target = np.clip(target, 0., .28)
        thrust_target = target
        if sensed_force is not None and self.mode == "constant_with_feedback":
            self.load_filtered += .25 * (sensed_force - self.load_filtered)
            thrust_target = np.clip(target + .50 * (target - self.load_filtered), 0., .28)
        self.force += np.clip(thrust_target - self.force, -1.8 * DT, 1.8 * DT)
        lateral = np.clip(-12 * (self.side @ p) - 5 * (self.side @ v), -.90, .90)
        desired_a = -self.force / MASS * self.axis
        if self.hold_cross:
            desired_a += lateral * self.side
        desired = limit(np.arctan(desired_a / G), math.radians(14))
        self.command += limit(desired - self.command, MAX_SLEW * DT)
        return self.command.copy(), float(target)


def fixture(t, state, axis, stiffness, damping):
    # Smoothly ramp the drive, then withdraw the fixture at PUSH_END.
    if t >= PUSH_END:
        return 0.
    ramp = .30
    u = min(t / ramp, 1.)
    hand_v = .37 * (3 * u**2 - 2 * u**3)
    hand_x = .37 * (ramp * (u**3 - .5 * u**4) + max(0., t - ramp))
    compression = hand_x - axis @ state[0]
    if compression <= 0.:
        return 0.
    return max(0., stiffness * compression + damping * (hand_v - axis @ state[1]))


def contact_run(fits, noise, seed, mode, *, hold_cross=True, heading_deg=65):
    axis = unit(heading_deg)
    plant = PlanarPlant(fits, noise, seed)
    push = PushController(mode, unit(heading_deg + plant.axis_error), hold_cross)
    release_step = round((PUSH_END + plant.release_lag) / DT)
    time = np.arange(release_step) * DT
    traces = []
    for tick, t in enumerate(time):
        state = plant.states[-1]
        sensed, imu = plant.measure()
        stiffness = 13 + (seed % 5 - 2)
        contact = fixture(t, state, axis, stiffness, 1.9)
        load_noise_n = .012 * noise.accel / CASES["stress"].accel
        load = max(0., contact + load_noise_n * plant.contact_noise[tick])
        command, raw_target = push.step(sensed, imu, load if t < PUSH_END and load > .015 else None)
        plant.step(command, contact, .10 + .02 * (seed % 4), axis)
        opposing_thrust = MASS * (-axis @ (G * np.tan(state[2])))
        traces.append([t, *(state[0] @ np.column_stack((axis, normal(axis)))), contact,
                       push.force, opposing_thrust, raw_target])
    return plant, axis, np.asarray(traces)


@dataclass(frozen=True)
class Reference:
    duration: float
    endpoint: np.ndarray
    derivatives: tuple

    def samples(self, time):
        return np.stack([poly(time) for poly in self.derivatives], axis=-1)


def septic(p, v, a, j, end, duration):
    """Same endpoint coefficients as firmware scaMake with zero bump."""
    c0, c1, c2, c3 = p - end, v * duration, a * duration**2 / 2, j * duration**3 / 6
    coefficients = np.array([p, c1, c2, c3,
                             -35*c0 - 20*c1 - 10*c2 - 4*c3,
                             84*c0 + 45*c1 + 20*c2 + 6*c3,
                             -70*c0 - 36*c1 - 15*c2 - 4*c3,
                             20*c0 + 10*c1 + 4*c2 + c3])
    return Polynomial(coefficients, domain=[0., duration], window=[0., 1.])


def target_reference(start, endpoint, duration):
    polys = tuple(septic(p, v, G * theta, G * rate, end, duration)
                  for p, v, theta, rate, end in zip(*start, endpoint))
    return Reference(duration, endpoint,
                     tuple(poly.deriv(order) for poly in polys for order in range(5)))


def stock_reference(start, axis, tail):
    """Free stop from prVelocityCurveInit with the default 3.6 m/s² ramp."""
    side = normal(axis)
    pos, vel = start[:2]
    speed = max(0., axis @ vel)
    tail_speed = min(speed, MAX_ACCEL * tail / 1.75)
    ramp = max(0., (speed - tail_speed) / MAX_ACCEL)
    tail_v = Polynomial(tail_speed * np.array([1, -1.75, 0, 0, 0, 5.25, -7, 2.5]),
                        domain=[0., tail], window=[0., 1.])
    pull = tail_v.integ()
    ramp_p = .5 * (speed + tail_speed) * ramp
    cross_v = septic(vel @ side, 0., 0., 0., 0., tail + ramp)
    cross_p = cross_v.integ()
    return {
        "duration": tail + ramp, "ramp": ramp, "tail": tail,
        "end": pos + (ramp_p + pull(tail)) * axis + cross_p(tail + ramp) * side,
        "origin": pos, "speed": speed, "ramp_p": ramp_p,
        "tail_p": tuple(pull.deriv(i) for i in range(5)),
        "cross_p": tuple(cross_p.deriv(i) for i in range(5)), "axis": axis, "side": side,
    }


def stock_samples(plan, time):
    t = np.minimum(time, plan["duration"])
    local = np.maximum(0., t - plan["ramp"])
    along = np.stack([p(local) for p in plan["tail_p"]], axis=-1)
    mask = t < plan["ramp"]
    along[mask] = np.column_stack((plan["speed"] * t[mask] - .5 * MAX_ACCEL * t[mask]**2,
                                  plan["speed"] - MAX_ACCEL * t[mask],
                                  np.full(mask.sum(), -MAX_ACCEL), np.zeros((mask.sum(), 2))))
    along[~mask, 0] += plan["ramp_p"]
    cross = np.stack([p(t) for p in plan["cross_p"]], axis=-1)
    sample = along[..., None] * plan["axis"] + cross[..., None] * plan["side"]
    sample[:, 0, :] += plan["origin"]
    sample[time >= plan["duration"], 1:, :] = 0.
    return sample


def nominal_inverse(a, j, snap, fit):
    return ((a + (snap + fit.drag * j) / fit.stiffness) / G - fit.bias) / fit.gain


def feasible(ref, axis, fits, previous):
    t = np.linspace(0., ref.duration, 101)
    x = ref.samples(t).reshape(len(t), 2, 5)
    if (np.min(x[:, :, 1] @ axis) < -1e-7
            or np.max(np.linalg.norm(x[:, :, 2], axis=1)) > MAX_ACCEL
            or np.max(np.linalg.norm(x[:, :, 3], axis=1)) > MAX_JERK):
        return False
    commands = np.stack([nominal_inverse(*x[:, i, 2:].T, fit)
                         for i, fit in enumerate(fits)], axis=-1)
    # Allow the tracker to handle the splice; leave authority for tracking error.
    return (np.max(np.linalg.norm(commands, axis=1)) <= .90 * MAX_ANGLE
            and np.max(np.linalg.norm(np.diff(commands, axis=0), axis=1))
            <= .90 * MAX_SLEW * (t[1] - t[0])
            and np.linalg.norm(commands[0] - previous) <= math.radians(8))


def plan_target(start, axis, cross_anchor, distance, duration, fits, previous):
    if not 0 <= distance <= DISTANCE_CEILING:
        return None, "outside_distance_ceiling"
    if start[1] @ axis < -1e-7:
        return None, "already_moving_backward"
    origin = start[0]
    side = normal(axis)
    # Position in the experiment is relative to the measured FC start.
    # Preserve the requested along distance before relaxing the deadline.
    times = np.sort(np.unique(np.r_[duration, np.arange(.30, 2.001, .05)]))
    times = sorted(times, key=lambda time: (abs(time - duration), time < duration))
    for time in times:
        endpoint = origin + distance * axis + (cross_anchor - origin @ side) * side
        ref = target_reference(start, endpoint, time)
        if feasible(ref, axis, fits, previous):
            return ref, DIRECT if abs(time - duration) < 1e-8 else RETIMED
    # A fallback changes the endpoint explicitly and respects a separate ceiling.
    along_speed = max(0., start[1] @ axis)
    for time in np.arange(.55, 2.001, .05):
        alternatives = sorted(set(np.clip(along_speed * time * np.array([.36, .44, .50, .58, .66]),
                                          .0, DISTANCE_CEILING)), key=lambda d: abs(d - distance))
        for alternative in alternatives:
            endpoint = origin + alternative * axis + (cross_anchor - origin @ side) * side
            ref = target_reference(start, endpoint, time)
            if feasible(ref, axis, fits, previous):
                return ref, FALLBACK
    return None, "no_plan"


def predict_axis(measured, axis_i, fit, plant):
    p, v, theta, omega = measured[:, axis_i]
    delay_left = fit.delay
    while delay_left > 1e-10:
        dt = min(DT, delay_left)
        index = len(plant.sent) - math.ceil(delay_left / DT)
        past = plant.past_command(index, axis_i)
        target = fit.gain * past + fit.bias
        mid_theta = theta + .5 * dt * omega
        mid_rate = omega + .5 * dt * (fit.stiffness * (target - theta) - fit.drag * omega)
        p += dt * (v + .5 * dt * G * theta)
        v += dt * G * mid_theta
        theta += dt * mid_rate
        omega += dt * (fit.stiffness * (target - mid_theta) - fit.drag * mid_rate)
        delay_left -= dt
    return p, v, theta, omega


def release_command(refs, measured, fits, plant, axis, position_pole, guard):
    pole = 12.
    command = np.empty(2)
    coasting_v = np.empty(2)
    for i, fit in enumerate(fits):
        p, v, theta, rate = predict_axis(measured, i, fit, plant)
        ref_p, ref_v, ref_a, ref_j, ref_snap = refs[i]
        a, j = G * theta, G * rate
        desired_snap = (ref_snap + position_pole * pole**3 * (ref_p - p)
                        + (pole**3 + 3 * position_pole * pole**2) * (ref_v - v)
                        + (3 * pole**2 + 3 * position_pole * pole) * (ref_a - a)
                        + (3 * pole + position_pole) * (ref_j - j))
        command[i] = nominal_inverse(a, j, desired_snap, fit)
        coasting_v[i] = v + (j + fit.drag * a) / fit.stiffness
    gain = np.array([fit.gain for fit in fits])
    bias = np.array([fit.bias for fit in fits])
    if guard:
        projected = G * (axis @ (gain * command + bias))
        correction = max(0., -pole * (axis @ coasting_v) - projected)
        command += correction * axis / (G * gain)
    limited = limit(command, MAX_ANGLE)
    return limited, np.linalg.norm(command) > MAX_ANGLE


def score_release(trace, request_d, request_t, duration, endpoint, status, sat):
    time, x, y, v, vy = trace[:, :5].T
    plan_i = int(np.argmin(abs(time - duration)))
    deadline_i = int(np.argmin(abs(time - request_t)))
    stop = (np.hypot(v, vy) <= STOP_SPEED) & (trace[:, 10] <= STOP_ACCEL)
    if request_d is not None:
        stop = stop & (np.abs(x - request_d) <= POSE_ERROR)
    dwell = int(round(STOP_DWELL / DT))
    settled = np.where(np.convolve(stop, np.ones(dwell + 1, dtype=int), mode="valid") == dwell + 1)[0]
    settle_time = float(time[settled[0]]) if len(settled) else None
    confirm_time = float(time[settled[0] + dwell]) if len(settled) else None
    return {
        "status": status, "planned_s": float(duration), "planned_m": float(endpoint),
        "requested_s": request_t, "requested_m": request_d,
        "endpoint_m": float(x[plan_i]), "endpoint_speed_m_s": float(np.hypot(v[plan_i], vy[plan_i])),
        "deadline_m": float(x[deadline_i]), "deadline_speed_m_s": float(np.hypot(v[deadline_i], vy[deadline_i])),
        "settled_s": settle_time, "confirmed_s": confirm_time,
        "by_requested_time": settle_time is not None and settle_time <= request_t + 1e-8,
        "confirmed_by_requested_time": confirm_time is not None and confirm_time <= request_t + 1e-8,
        "late_m": float(x[-1]), "max_cross_m": float(np.max(np.abs(y))),
        "max_rollback_m": float(np.max(np.maximum.accumulate(x) - x)),
        "minimum_velocity_m_s": float(np.min(v)), "saturation_fraction": float(np.mean(sat)),
    }


def run_release(plant, axis, fits, duration, distance=None, *, cross_anchor=None):
    start, _ = plant.measure()
    true_start = plant.states[-1][0].copy()
    start_tick = len(plant.sent)
    previous = plant.sent[-1].copy() if start_tick else plant.initial_command.copy()
    side = normal(axis)
    release_info = {"release_speed_m_s": float(plant.states[-1][1] @ axis),
                    "release_tilt_deg": math.degrees(np.linalg.norm(plant.states[-1][2])),
                    "trigger_lag_s": plant.release_lag if start_tick else 0.,
                    "steps_before_release": start_tick}
    if start_tick:
        physical_release = plant.states[round(PUSH_END / DT)][0]
        release_info["motion_before_trigger_m"] = float((true_start - physical_release) @ axis)
    control_axis = axis
    if distance is None:
        speed = np.linalg.norm(start[1])
        if speed > 1e-6:
            control_axis = start[1] / speed
        plan = stock_reference(start, control_axis, duration)
        planned_t, endpoint = plan["duration"], plan["end"]
        if planned_t < 0.30 - 1e-10:
            raise ValueError("stock comparison requires tails of at least 0.30 s")
        status = "free_stop"
    else:
        anchor = float(start[0] @ side) if cross_anchor is None else cross_anchor
        plan, status = plan_target(start, axis, anchor, distance, duration, fits, previous)
        if plan is None:
            return {"status": status, "requested_s": duration, "requested_m": distance,
                    "by_requested_time": False, **release_info}, None
        planned_t, endpoint = plan.duration, plan.endpoint
    ticks = int(math.ceil((max(duration, planned_t) + .55) / DT))
    time = np.arange(ticks + 1) * DT
    if distance is None:
        per_axis = [stock_samples(plan, time + fit.delay)[:, :, i] for i, fit in enumerate(fits)]
    else:
        per_axis = []
        for i, fit in enumerate(fits):
            t = time + fit.delay
            per_axis.append(plan.samples(np.minimum(t, planned_t))[:, i*5:(i+1)*5])
            per_axis[-1][t >= planned_t, 1:] = 0.
    trace, sat = [], []
    for tick, t in enumerate(time):
        p, v, theta, _ = plant.states[-1]
        sensed, _ = plant.measure()
        after_curve = t >= planned_t
        ref = np.array([per_axis[i][tick] for i in range(2)])
        # Score stock at its reference endpoint before this common model hold.
        command, saturated = release_command(
            ref, sensed, fits, plant, control_axis, 3. if (distance is not None or after_curve) else 0.,
            guard=not after_curve)
        if distance is not None:
            command = previous + limit(command - previous, MAX_SLEW * DT)
        previous = command
        acceleration = G * np.tan(theta) + plant.disturbance - .12 * v
        trace.append([t, (p - true_start) @ axis, (p - true_start) @ side, v @ axis, v @ side,
                      acceleration @ axis, math.degrees(np.linalg.norm(theta)),
                      math.degrees(np.linalg.norm(command)), (ref[:, 0] - true_start) @ axis,
                      ref[:, 1] @ axis, np.linalg.norm(acceleration)])
        if not after_curve:
            sat.append(saturated)
        plant.step(command)
    trace = np.asarray(trace)
    row = score_release(trace, distance, duration, planned_t, (endpoint - start[0]) @ axis, status, sat)
    row.update(release_info)
    if start_tick:
        row["endpoint_from_unload_m"] = row["endpoint_m"] + row["motion_before_trigger_m"]
        row["settled_from_unload_s"] = (
            None if row["settled_s"] is None else row["settled_s"] + plant.release_lag)
        row["confirmed_from_unload_s"] = (
            None if row["confirmed_s"] is None else row["confirmed_s"] + plant.release_lag)
    return row, trace


def release_case(fits, noise, seed, speed, heading, tilt_deg=0., rate_deg_s=0.):
    axis = unit(heading)
    tilt = math.radians(tilt_deg) * axis
    rate = math.radians(rate_deg_s) * axis
    initial_command = np.array([(angle - fit.bias) / fit.gain
                                for angle, fit in zip(tilt, fits)])
    plant = PlanarPlant(fits, noise, seed, speed * axis, tilt, rate, initial_command)
    return plant, axis


def store_csv(path, rows):
    fields = list(dict.fromkeys(field for row in rows for field in row))
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def sweep(fits, replicates):
    push_rows, release_rows, examples = [], [], {}
    push_modes = ("ZT", "impedance", "impedance_no_cross", "constant_low", "constant",
                  "constant_with_feedback", "viscous", "inertia_filtered", "inertia_raw")
    for case_name, noise in CASES.items():
        seeds = [17] if case_name == "clean" else range(17, 17 + replicates)
        for seed in seeds:
            for name in push_modes:
                mode = "impedance" if name == "impedance_no_cross" else name
                plant, axis, trace = contact_run(
                    fits, noise, seed, mode, hold_cross=name not in ("ZT", "impedance_no_cross"))
                time, x, y, force, cmd, thrust, raw = trace.T
                middle = (time >= .24) & (time <= .70)
                before_unload = time < PUSH_END
                push_rows.append({
                    "case": case_name, "seed": seed, "mode": name,
                    "peak_cross_m": float(np.max(np.abs(y[before_unload]))),
                    "unload_parallel_m": float(x[before_unload][-1]),
                    "mean_contact_n": float(np.mean(force[middle])),
                    "mean_thrust_n": float(np.mean(thrust[middle])),
                    "mean_force_command_n": float(np.mean(cmd[middle])),
                    "contact_fraction": float(np.mean(force[middle] > .01)),
                    "thrust_command_rmse_n": float(np.sqrt(np.mean((thrust[middle]-cmd[middle])**2))),
                    "contact_command_rmse_n": float(np.sqrt(np.mean((force[middle]-cmd[middle])**2))),
                    "contact_target_rmse_n": float(np.sqrt(np.mean((force[middle]-raw[middle])**2))),
                    "raw_command_step_rms_n": float(np.sqrt(np.mean(np.diff(raw[middle])**2))),
                    "limited_command_step_rms_n": float(np.sqrt(np.mean(np.diff(cmd[middle])**2))),
                })
                if case_name == "stress" and seed == 17:
                    examples[f"push_{name}"] = trace
                if name == "impedance":
                    result, timeline = run_release(plant, axis, fits, .90, .14, cross_anchor=0.)
                    release_rows.append({"experiment": "continuous", "case": case_name, "seed": seed,
                                         "scenario": "push_to_release", "method": "target", **result})
                    if case_name == "stress" and seed == 17 and timeline is not None:
                        examples["release_continuous"] = timeline
                    if case_name == "stress":
                        relaxed_plant, relaxed_axis, _ = contact_run(fits, noise, seed, mode)
                        relaxed, _ = run_release(relaxed_plant, relaxed_axis, fits, 1.10, .14, cross_anchor=0.)
                        release_rows.append({"experiment": "continuous", "case": case_name, "seed": seed,
                                             "scenario": "push_to_release_relaxed", "method": "target",
                                             **relaxed})
    for seed in range(17, 17 + replicates):
        plant, axis, _ = contact_run(fits, LATE_TRIGGER, seed, "impedance")
        result, _ = run_release(plant, axis, fits, .90, .14, cross_anchor=0.)
        release_rows.append({"experiment": "continuous", "case": "late_trigger", "seed": seed,
                             "scenario": "push_to_release", "method": "target", **result})

    scenarios = {
        # speed, world heading, initial thrust tilt, initial tilt rate, D, T
        "slow_short": (.10, 90, 0, 0, .014, .30),
        "nominal": (.60, 90, 0, 0, .180, .70),
        "retime_deadline": (.60, 90, 0, 0, .180, .30),
        "fast_deadline": (.80, 90, 0, 0, .160, .30),
        "near": (.60, 90, 0, 0, .040, .70),
        "far": (.30, 35, 0, 0, .300, 1.10),
        "far_relaxed": (.30, 35, 0, 0, .300, 1.25),
        "tilted_outward": (.60, 0, 5, 15, .180, .70),
        "tilted_inward": (.60, 65, -6, -20, .160, .70),
    }
    for case_name, noise in CASES.items():
        seeds = [17] if case_name == "clean" else range(17, 17 + replicates)
        for seed in seeds:
            for scenario, (speed, heading, tilt, rate, distance, duration) in scenarios.items():
                plant, axis = release_case(fits, noise, seed, speed, heading, tilt, rate)
                result, timeline = run_release(plant, axis, fits, duration, distance)
                release_rows.append({"experiment": "fixed_target", "case": case_name, "seed": seed,
                                     "scenario": scenario, "method": "target", **result})
                if case_name == "clean" and timeline is not None:
                    examples[f"target_{scenario}"] = timeline
            for speed in (.20, .40, .60, .80):
                for tail in (.30, 1.20):
                    plant, axis = release_case(fits, noise, seed, speed, 90)
                    result, timeline = run_release(plant, axis, fits, tail)
                    release_rows.append({"experiment": "stock_tail", "case": case_name, "seed": seed,
                                         "scenario": f"{speed:.2f} m/s", "method": f"tail {tail:g} s",
                                         **result})
                    if case_name == "clean" and speed in (.60, .80):
                        examples[f"stock_{speed:g}_{tail:g}"] = timeline
    return push_rows, release_rows, examples


def summary(rows, groups, fields):
    result = {}
    for row in rows:
        key = " | ".join(row[group] for group in groups)
        result.setdefault(key, []).append(row)
    return {key: {
        "n": len(group), "status": {status: sum(row.get("status") == status for row in group)
                                    for status in sorted({row["status"] for row in group
                                                          if "status" in row})},
        "by_requested_time": sum(row.get("by_requested_time", False) for row in group),
        "confirmed_by_requested_time": sum(row.get("confirmed_by_requested_time", False) for row in group),
        **{field: {quantile: float(np.percentile(values, percentile))
                   for quantile, percentile in (("p05", 5), ("median", 50), ("p95", 95))}
           for field in fields
           if (values := [row[field] for row in group if row.get(field) is not None])},
    } for key, group in result.items()}


def archived_release_context(path):
    """Describe a prior replay cohort without changing or reclassifying it."""
    rows = []
    for source in sorted(path.glob("*/branch.json")):
        data = json.loads(source.read_text())
        metrics = data.get("real_metrics", {})
        if metrics.get("release") == "scurve" and metrics.get("detector") == "model":
            rows.append({"id": data["id"], "release_speed_m_s": data["release_event"]["xy_speed_m_s"],
                         "release_delay_ms": metrics["release_delay_ms"]})
    if not rows:
        return None
    return {"source": str(path), "summary": summary(
        [{**row, "cohort": "KID with S-curve"} for row in rows], ("cohort",),
        ("release_speed_m_s", "release_delay_ms")), "rows": rows}


def plot(out, examples, push_rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"ZT": "#6B7280", "impedance": "#145DA0", "impedance_no_cross": "#CE6A33",
              "constant": "#208579", "viscous": "#8C55A3"}
    labels = {"ZT": "ZT", "impedance": "Stiffness + damping",
              "impedance_no_cross": "Stiffness + damping, no lateral control",
              "constant": "Constant force", "viscous": "Viscous friction"}
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False})
    fig, axs = plt.subplots(2, 2, figsize=(12.8, 7.8), layout="constrained")
    contact, lateral, baseline, targets = axs.flat
    for name, color in colors.items():
        t, _, y, f, cmd, _, _ = examples[f"push_{name}"].T
        mask = t < PUSH_END
        if name != "impedance_no_cross":
            contact.plot(t[mask], f[mask], label=labels[name], color=color, lw=1.8)
        if name == "impedance":
            contact.plot(t[mask], cmd[mask], ls="--", color=colors[name], lw=1.1,
                         label="Stiffness + damping setpoint")
    contact.set(xlabel="Time from push onset (s)", ylabel="Fixture contact force (N)",
                title="Push · Contact force in one stress trial")
    contact.legend(frameon=False, fontsize=9)
    lateral_modes = ("ZT", "impedance_no_cross", "impedance", "constant", "viscous")
    for i, name in enumerate(lateral_modes):
        low, median, high = np.percentile(
            [100 * row["peak_cross_m"] for row in push_rows
             if row["case"] == "stress" and row["mode"] == name], [5, 50, 95])
        lateral.errorbar(median, i, xerr=[[median - low], [high - median]], capsize=4,
                         color=colors[name], fmt="o")
    lateral.set(yticks=range(len(lateral_modes)), yticklabels=[
        "ZT", "Stiffness + damping\nwithout lateral hold", "Stiffness + damping",
        "Constant force", "Viscous friction"],
        xlabel="Peak lateral drift (cm) · Median and 5th–95th percentile",
        title="Push · Lateral drift across 30 stress trials", xlim=(0, 6.3))
    lateral.invert_yaxis()
    for tail, color in [(.30, "#CE6A33"), (1.20, "#145DA0")]:
        t, _, _, v, *_ = examples[f"stock_0.8_{tail:g}"].T
        actual_curve_t = tail + max(0., (.8 - MAX_ACCEL * tail / 1.75) / MAX_ACCEL)
        in_curve = t < actual_curve_t
        end_v = np.interp(actual_curve_t, t, v)
        baseline.plot(np.r_[t[in_curve], actual_curve_t], np.r_[v[in_curve], end_v],
                      label=f"{tail:g} s tail", lw=2, color=color)
        baseline.scatter(actual_curve_t, end_v, color=color, s=28, zorder=4)
        baseline.axvline(actual_curve_t, color=color, lw=1, alpha=.75, ls="--")
    baseline.axhspan(-STOP_SPEED, STOP_SPEED, color="#d0e6e4", alpha=.6,
                     label="Speed tolerance")
    baseline.set(xlim=(0, 1.30), ylim=(-.075, .85),
                 xlabel="Time from release trigger (s)", ylabel="Along-axis speed (m/s)",
                 title="Release · Existing S-curve at 0.8 m/s")
    baseline.legend(frameon=False, fontsize=9)
    for name, goal, label, color in [
        ("nominal", (.70, 18), "18 cm / 0.70 s", "#145DA0"),
        ("fast_deadline", (.30, 16), "16 cm / 0.30 s → fallback", "#CE6A33"),
        ("far", (1.10, 30), "30 cm / 1.10 s", "#208579"),
    ]:
        key = f"target_{name}"
        if key in examples:
            time, x, *_ = examples[key].T
            targets.plot(time, 100 * x, lw=2, label=label, color=color)
            targets.scatter(*goal, facecolor="white", edgecolor=color, s=40, zorder=4)
    targets.set(xlabel="Time from release trigger (s)", ylabel="Along-axis displacement (cm)",
                title="Release · Targeted S-curve trajectories", xlim=(0, 1.38))
    targets.legend(frameon=False, fontsize=9, title="Open circles show requests", title_fontsize=9)
    for ax in axs.flat:
        ax.grid(axis="y", alpha=.18)
    fig.suptitle("Force rendering and distance–time control · Offline LB11 model", fontsize=15, weight="bold")
    fig.savefig(out / "push_release.png", dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", type=Path, default=FIT_PATH)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--replicates", type=int, default=30)
    args = parser.parse_args()
    if args.replicates < 1:
        parser.error("--replicates must be positive")
    fits, provenance = load_fits(args.calibration)
    push, release, examples = sweep(fits, args.replicates)
    args.output.mkdir(parents=True, exist_ok=True)
    store_csv(args.output / "push_trials.csv", push)
    store_csv(args.output / "release_trials.csv", release)
    np.savez_compressed(args.output / "example_traces.npz", **examples)
    data = {
        "calibration": {**provenance, "fits": {axis: asdict(fit)
                                               for axis, fit in zip(("pitch", "roll"), fits)}},
        "noise": {name: asdict(noise) for name, noise in {**CASES, "late_trigger": LATE_TRIGGER}.items()},
        "archived_release_context": archived_release_context(ARCHIVED_RELEASES),
        "trace_columns": {
            "push": ["time_s", "along_m", "cross_m", "contact_n", "limited_command_n",
                     "opposing_thrust_n", "material_target_n"],
            "release": ["time_s", "along_m", "cross_m", "along_speed_m_s", "cross_speed_m_s",
                        "along_acceleration_m_s2", "tilt_deg", "command_deg", "along_reference_m",
                        "along_speed_reference_m_s", "speed_derivative_norm_m_s2"],
        },
        "mass_kg": MASS, "step_s": DT, "push_withdrawal_s": PUSH_END,
        "limits": {"max_angle_deg": math.degrees(MAX_ANGLE),
                   "max_slew_deg_s": math.degrees(MAX_SLEW),
                   "max_reference_acceleration_m_s2": MAX_ACCEL,
                   "max_reference_jerk_m_s3": MAX_JERK, "distance_ceiling_m": DISTANCE_CEILING},
        "settle_thresholds": {"distance_error_m": POSE_ERROR, "speed_m_s": STOP_SPEED,
                              "acceleration_m_s2": STOP_ACCEL, "dwell_s": STOP_DWELL},
        "push": summary(push, ("case", "mode"), (
            "peak_cross_m", "unload_parallel_m", "mean_contact_n", "mean_thrust_n",
            "mean_force_command_n", "contact_fraction", "thrust_command_rmse_n",
            "contact_command_rmse_n", "contact_target_rmse_n",
            "raw_command_step_rms_n", "limited_command_step_rms_n")),
        "release": summary(release, ("experiment", "case", "scenario", "method"), (
            "planned_s", "planned_m", "endpoint_m", "endpoint_speed_m_s", "deadline_m",
            "deadline_speed_m_s", "settled_s", "confirmed_s", "late_m", "max_cross_m",
            "max_rollback_m", "minimum_velocity_m_s",
            "saturation_fraction", "release_speed_m_s", "release_tilt_deg", "trigger_lag_s",
            "motion_before_trigger_m", "endpoint_from_unload_m", "settled_from_unload_s",
            "confirmed_from_unload_s")),
    }
    (args.output / "summary.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    plot(args.output, examples, push)
    print(f"{len(push)} push runs, {len(release)} release runs. {args.output}")


if __name__ == "__main__":
    main()
