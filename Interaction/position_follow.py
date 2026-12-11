"""Velocity-following position packets for the opt-in level_coast behavior.

The FC position PID produces a BODY-YAW-frame velocity target, not a position
increment per packet. Invert its confirmed P gains instead of assuming that
``p + v * loop_dt`` requests velocity v. XY I/D/feedforward are disabled for
this experiment while grounded; the ordinary Z and attitude/rate loops remain.
"""

import json
import math
import os
from pathlib import Path

import numpy as np

from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters


POSITION_KP = ('posCtlPid.xKp', 'posCtlPid.yKp')
VELOCITY_KP = ('velCtlPid.vxKp', 'velCtlPid.vyKp')
VELOCITY_LIMIT = ('posCtlPid.xVelMax', 'posCtlPid.yVelMax')
SUPPRESSED_GAINS = tuple(
    f'posCtlPid.{axis}{term}' for axis in ('x', 'y') for term in ('Ki', 'Kd', 'Kff')
) + tuple(
    f'velCtlPid.v{axis}{term}' for axis in ('x', 'y') for term in ('Ki', 'Kd', 'KFF')
)
DEFAULTS = {
    'contact_velocity_retention': 1.0,
    'coast_velocity_retention': 0.0,
    'coast_transition_s': 0.5,
    'max_brake_acceleration_m_s2': 0.8,
    'max_offset_enabled': True,
    'max_offset_m': 0.6,
}


def validate_position_follow(options):
    if not isinstance(options, dict):
        raise ValueError('level_coast.position_control must be a mapping')
    unknown = set(options) - set(DEFAULTS)
    if unknown:
        raise ValueError('unknown position_control options: ' + ', '.join(sorted(unknown)))
    values = dict(DEFAULTS, **options)
    if type(values['max_offset_enabled']) is not bool:
        raise ValueError('position_control.max_offset_enabled must be boolean')
    for key, value in values.items():
        if key == 'max_offset_enabled':
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'position_control.{key} must be finite')
        values[key] = float(value)
    if not 0 < values['contact_velocity_retention'] <= 1:
        raise ValueError('contact_velocity_retention must be in (0, 1]')
    if not 0 <= values['coast_velocity_retention'] < values['contact_velocity_retention']:
        raise ValueError('coast_velocity_retention must be below contact_velocity_retention')
    for key in ('coast_transition_s', 'max_brake_acceleration_m_s2', 'max_offset_m'):
        if values[key] <= 0:
            raise ValueError(f'position_control.{key} must be positive')
    return values


def _finite_parameters(values, names):
    if set(values) != set(names):
        raise ValueError('unexpected position-follow PID parameters')
    result = {key: float(value) for key, value in values.items()}
    if any(not math.isfinite(v) or not 0 <= v <= 10000 for v in result.values()):
        raise ValueError('invalid position-follow PID parameter')
    return result


class PositionFollowPidContext:
    """Grounded-only temporary gains, with recovery after interrupted runs.

    Never store changed values to FC persistent storage. Keep the backup until
    all original gains are freshly confirmed after landing or on next startup.
    No gain writes or parameter round trips occur in the flight-command loop.
    """

    def __init__(self, cf, backup_path):
        self.cf = cf
        self.path = Path(backup_path)
        self.prepared = False
        self.parameters = None

    def restore(self):
        self.prepared = False
        if not self.path.exists():
            return
        data = json.loads(self.path.read_text())
        if data.get('schema') != 1:
            raise ValueError('unsupported position-follow PID backup')
        original = _finite_parameters(data['gains'], SUPPRESSED_GAINS)
        for name, value in original.items():
            self.cf.param.set_value(name, str(value))
        confirm_firmware_mode_parameters(self.cf.param, expected=original)
        self.path.unlink()

    def prepare(self):
        names = POSITION_KP + VELOCITY_KP + VELOCITY_LIMIT + SUPPRESSED_GAINS
        toc = getattr(getattr(self.cf.param, 'toc', None), 'toc', {})
        for name in names:
            group, item = name.split('.')
            if item not in toc.get(group, {}):
                raise RuntimeError(f'position-follow requires existing parameter {name}')
        original = _finite_parameters({k: self.cf.param.get_value(k) for k in names}, names)
        if any(original[k] <= 0 for k in POSITION_KP + VELOCITY_KP + VELOCITY_LIMIT):
            raise ValueError('position-follow requires positive XY P gains and speed limits')
        confirm_firmware_mode_parameters(self.cf.param, expected={
            **original, 'stabilizer.controller': 1,
        })
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open('x') as stream:
            json.dump({'schema': 1, 'gains': {k: original[k] for k in SUPPRESSED_GAINS}}, stream)
            stream.flush()
            os.fsync(stream.fileno())
        for name in SUPPRESSED_GAINS:
            self.cf.param.set_value(name, '0')
        self.parameters = {**original, **dict.fromkeys(SUPPRESSED_GAINS, 0.)}
        confirm_firmware_mode_parameters(self.cf.param, expected={
            **self.parameters, 'stabilizer.controller': 1,
        })
        self.prepared = True

    def verify(self):
        if not self.prepared:
            raise RuntimeError('position-follow PID context is not prepared')
        confirm_firmware_mode_parameters(self.cf.param, expected={
            **self.parameters, 'stabilizer.controller': 1,
        })


class PositionVelocityFollower:
    """Re-anchor every fresh command to measured XY; never integrate a stale path.

    Onboard velocity compensates the FC velocity PID; motion_velocity supplies
    the physical motion reference (checked Vicon KF in level_coast). Coast
    smoothly lowers the retained fraction to damp motion on BOTH horizontal
    axes. Limit the nominal braking tilt via its equivalent acceleration.
    These are setpoint bounds, not a guarantee about physical acceleration.
    """

    def __init__(self, parameters, options, *, push_acceleration_limit=None):
        self.options = validate_position_follow(options)
        if (push_acceleration_limit is not None
                and (not math.isfinite(push_acceleration_limit) or push_acceleration_limit <= 0.)):
            raise ValueError('push acceleration limit must be finite and positive')
        self.push_acceleration_limit = push_acceleration_limit
        self.kp = np.array([parameters[k] for k in POSITION_KP], dtype=float)
        self.kv = np.array([parameters[k] for k in VELOCITY_KP], dtype=float)
        self.velocity_limit = np.array([parameters[k] for k in VELOCITY_LIMIT], dtype=float)
        if any(np.any(~np.isfinite(x)) or np.any(x <= 0) for x in (self.kp, self.kv, self.velocity_limit)):
            raise ValueError('invalid confirmed position-follow gains/limits')
        if any(float(parameters[k]) != 0 for k in SUPPRESSED_GAINS):
            raise ValueError('position-follow requires confirmed zero XY I/D/feedforward')
        self.phase = None
        self.coast_started = None
        self.last_time = None

    def reset(self):
        self.phase = None
        self.coast_started = None
        self.last_time = None

    def target(self, position, velocity, yaw_rad, timestamp, phase, height, *, capture=False,
               motion_velocity=None, motion_position=None, motion_reference=None,
               push_assist_acceleration=None):
        """Invert FC PID using onboard velocity and a separate motion reference.

        Omitting motion_velocity preserves the single-estimate API for callers
        outside level_coast. The flight loop always supplies checked Vicon KF.
        A contact motion_reference gives desired world XY position and velocity.
        Its position error is relative to measured motion_position.
        push_assist_acceleration gives additional world XY acceleration in m/s^2.
        """
        p, v = np.asarray(position, dtype=float), np.asarray(velocity, dtype=float)
        motion = v if motion_velocity is None else np.asarray(motion_velocity, dtype=float)
        if (p.shape != (3,) or v.shape != (3,) or not np.all(np.isfinite(p))
                or not np.all(np.isfinite(v)) or motion.shape != (3,)
                or not np.all(np.isfinite(motion))
                or not all(math.isfinite(x) for x in (yaw_rad, timestamp, height))):
            raise ValueError('position-follow requires finite position, velocity and yaw')
        if phase not in ('contact', 'coast'):
            raise ValueError('position-follow target requires contact or coast')
        if self.last_time is not None and timestamp <= self.last_time:
            raise ValueError('position-follow only advances on fresh state')
        self.last_time = timestamp
        if phase != self.phase:
            self.coast_started = timestamp if phase == 'coast' else None
        self.phase = phase
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        world_to_body = np.array([[c, s], [-s, c]])
        body_velocity = world_to_body @ v[:2]
        body_motion_velocity = world_to_body @ motion[:2]
        retention = self.options['contact_velocity_retention']
        if phase == 'coast':
            fraction = min(1., (timestamp - self.coast_started) / self.options['coast_transition_s'])
            blend = fraction * fraction * (3. - 2. * fraction)
            retention += blend * (self.options['coast_velocity_retention'] - retention)
        reference = None
        if motion_reference is not None:
            reference = np.asarray(motion_reference, dtype=float)
            motion_position = np.asarray(motion_position, dtype=float)
            if (phase != 'contact' or capture or reference.shape != (2, 2)
                    or motion_position.shape != (3,) or not np.all(np.isfinite(reference))
                    or not np.all(np.isfinite(motion_position))):
                raise ValueError('an inertial position reference requires finite contact motion')
            position_error = world_to_body @ (reference[0] - motion_position[:2])
            reference_velocity = world_to_body @ reference[1] + self.kp * position_error
            delta_v = reference_velocity - body_motion_velocity
        else:
            delta_v = (retention - 1.) * body_motion_velocity
        acceleration_limit = self.options['max_brake_acceleration_m_s2']
        assist_status = {}
        if push_assist_acceleration is not None:
            push_limit = self.push_acceleration_limit
            assist = np.asarray(push_assist_acceleration, dtype=float)
            if (reference is None or push_limit is None or assist.shape != (2,)
                    or not np.all(np.isfinite(assist))):
                raise ValueError('push assist requires a finite acceleration, contact reference and push limit')
            feedback = 9.81 * np.radians(self.kv * delta_v)
            requested = feedback + world_to_body @ assist
            norm = float(np.linalg.norm(requested))
            # Convert the combined acceleration to the attitude expected from
            # the firmware velocity P loop, then apply the push-only limit.
            tilt_per_acceleration = math.degrees(math.atan2(norm, 9.81)) / norm if norm else 0.
            delta_v = tilt_per_acceleration * requested / self.kv
            acceleration_limit = push_limit
            assist_status = {
                'position_push_assist_acceleration_xy_m_s2': assist.tolist(),
                'position_push_requested_acceleration_xy_m_s2': (world_to_body.T @ requested).tolist(),
                'position_push_acceleration_limited': norm > push_limit,
            }
        nominal_tilt = -self.kv * delta_v
        tilt_limit = math.degrees(math.atan(acceleration_limit / 9.81))
        magnitude = float(np.linalg.norm(nominal_tilt))
        if magnitude > tilt_limit:
            delta_v *= tilt_limit / magnitude
        motion_target = body_motion_velocity + delta_v
        stop_projection = None
        if capture:
            # Low-speed hold: a P-only velocity loop has the small-angle decay
            # rate g * radians(Kv). Its free-stop projection v / rate avoids
            # putting a fixed target immediately behind a still-moving drone.
            # This is a nominal capture approximation; attitude lag is not zero.
            stop_projection = body_motion_velocity / (9.81 * np.radians(self.kv))
            capture_velocity = np.minimum(np.abs(body_motion_velocity), np.abs(self.kp * stop_projection))
            motion_target = np.sign(body_motion_velocity) * np.maximum(
                np.abs(motion_target), capture_velocity)
            delta_v = motion_target - body_motion_velocity
        # FC computes its velocity error against onboard EKF, even when Vicon
        # measures different motion. Invert that loop to request only delta_v.
        desired_body_velocity = body_velocity + delta_v
        if np.any(np.abs(desired_body_velocity) > self.velocity_limit):
            raise ValueError('position-follow target exceeds confirmed FC velocity limit')
        offset = world_to_body.T @ (desired_body_velocity / self.kp)
        if (self.options['max_offset_enabled']
                and np.linalg.norm(offset) > self.options['max_offset_m']):
            raise ValueError('position-follow target exceeds maximum lookahead distance')
        target = np.array([*(p[:2] + offset), height])
        return target, {
            'position_command_m': target.tolist(),
            'position_offset_m': offset.tolist(),
            'position_velocity_target_m_s': (world_to_body.T @ desired_body_velocity).tolist(),
            'position_onboard_velocity_m_s': v.tolist(),
            'position_motion_velocity_m_s': motion.tolist(),
            'position_motion_velocity_target_m_s': (world_to_body.T @ motion_target).tolist(),
            'position_velocity_correction_m_s': (world_to_body.T @ delta_v).tolist(),
            'position_capture_stop_projection_m': (
                (world_to_body.T @ stop_projection).tolist() if stop_projection is not None else None),
            'position_velocity_retention_requested': retention if reference is None else None,
            'position_nominal_pitch_roll_deg': (-self.kv * delta_v).tolist(),
            'position_capture_projected': bool(capture),
            **assist_status,
            **({} if reference is None else {
                'position_inertial_reference_xy_m': reference[0].tolist(),
                'position_inertial_reference_velocity_xy_m_s': reference[1].tolist(),
            }),
        }
