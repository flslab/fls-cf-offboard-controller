"""Vicon-referenced, velocity-compensated capture and hover for level_coast.

The physical hover anchor is distinct from the position packet used to invert
the FC's P-only cascade. Never freeze a transient velocity-bias compensation.
This is a bounded offboard controller, not a guarantee about physical motion.
"""
import math
import numpy as np

from Interaction.position_follow import PositionVelocityFollower

IMPULSE_ENDPOINT_ACCEL_CAP_M_S2 = .35
IMPULSE_ENDPOINT_POSITION_TOLERANCE_M = .010
REVERSE_HANDOFF_SPEED_M_S = .01
REVERSE_HANDOFF_DISTANCE_M = .005

DEFAULTS = {
    'enabled': True,
    'transition_s': .25,
    'max_jerk_m_s3': 2.0,
    'scurve_brake_release_s': .08,
    'scurve_brake_release_max_jerk_m_s3': 4.0,
    'settle_speed_m_s': .02,
    'settle_tilt_deg': .5,
    'settle_rate_deg_s': 5.0,
    'settle_acceleration_m_s2': .35,
    'settle_dwell_s': .10,
    'acceleration_filter_s': .08,
    'timeout_s': 3.0,  # Legacy configuration accepted; capture no longer times out.
    'max_sample_gap_s': .10,
    'max_vicon_skew_s': .035,
    'max_command_age_s': .05,
}


def validate_position_handoff(options):
    if not isinstance(options, dict):
        raise ValueError('level_coast.position_handoff must be a mapping')
    unknown = set(options) - set(DEFAULTS)
    if unknown:
        raise ValueError('unknown position_handoff options: ' + ', '.join(sorted(unknown)))
    result = dict(DEFAULTS, **options)
    if type(result['enabled']) is not bool:
        raise ValueError('position_handoff.enabled must be boolean')
    for key in set(DEFAULTS) - {'enabled'}:
        value = result[key]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'position_handoff.{key} must be finite and positive')
        result[key] = float(value)
    if result['max_vicon_skew_s'] > .035 or result['max_command_age_s'] > .05:
        raise ValueError('position_handoff cannot widen Vicon/command freshness ceilings')
    return result


def smooth_hover_transition_enabled(options):
    """Master switch for both compensated capture and legacy forward projection."""
    enabled = options.get('smooth_hover_transition', True)
    if type(enabled) is not bool:
        raise ValueError('level_coast.smooth_hover_transition must be boolean')
    return enabled


def handoff_enabled(config):
    options = config.get('level_coast') or {}
    values = validate_position_handoff(options.get('position_handoff', {}))
    return (config.get('behavior') == 'level_coast'
            and options.get('coasting_enabled', True)
            and smooth_hover_transition_enabled(options) and values['enabled'])


def add_handoff_logs(selected, mission):
    config = (mission.get('Interaction') or {}).get('config') or {}
    if not handoff_enabled(config):
        return selected
    # Two existing FC values, one 8-byte block at 50 Hz. Required only to seed
    # capture from the outgoing commanded attitude, not an assumed level pose.
    return {**selected, 'POSITION_HANDOFF': {'log_period_ms': 20,
        **{key: {'type': 'float', 'data': []} for key in ('controller.roll', 'controller.pitch')}}}


class FreshAttitudeCommandUnavailable(RuntimeError):
    """No command packet currently meets the capture seed freshness limits."""


class PositionHandoffEnvelopeExceeded(ValueError):
    def __init__(self, acceleration, limit):
        self.acceleration = acceleration
        self.limit = limit
        super().__init__('Outgoing attitude command exceeds position handoff envelope')


def incoming_attitude_command(log_manager, state_time, now, max_age,
                              *, state_cf_timestamp_ms=None):
    if state_cf_timestamp_ms is None:
        packet, skew = log_manager.get_nearest_group_log_data('POSITION_HANDOFF', state_time)
        clock = 'host'
    else:
        packet, skew = log_manager.get_nearest_group_log_data_by_cf_timestamp(
            'POSITION_HANDOFF', state_cf_timestamp_ms)
        clock = 'firmware'
    # Validate the packet actually selected, not a separately read latest time.
    # A newer callback must not make an older command look fresh.
    stamp = None if not packet else packet.get('time')
    if (not packet or skew is None or not math.isfinite(skew) or abs(skew) > max_age
            or stamp is None or not math.isfinite(stamp) or not -.02 <= now-stamp <= max_age):
        age = None if stamp is None or not math.isfinite(stamp) else now-stamp
        raise FreshAttitudeCommandUnavailable('Position handoff requires fresh controller roll/pitch commands '
            f'(pair_clock={clock}, command_age_s={age}, state_skew_s={skew}, '
            f'max_age_s={max_age}, state_time={state_time}, command_time={stamp}, now={now})')
    rp = np.array([packet['controller.roll'], packet['controller.pitch']], dtype=float)
    if not np.isfinite(rp).all():
        raise ValueError('Position handoff command is not finite')
    return rp


def _quintic_blend(fraction):
    return fraction**3 * (10 - 15*fraction + 6*fraction*fraction)


class PositionHandoff:
    def __init__(self, parameters, position_options, options, *, scurve_brake_release=False):
        pid = PositionVelocityFollower(parameters, position_options)
        self.kp, self.kv, self.velocity_limit = pid.kp, pid.kv, pid.velocity_limit
        self.position_options = pid.options
        self.options = validate_position_handoff(options)
        self.scurve_brake_release = scurve_brake_release
        self.reset()

    def reset(self):
        self.started = self.last_time = self.last_motion_time = None
        self.anchor = self.goal = self.last_motion_velocity = self.initial_acceleration = None
        self.cross_axis = self.cross_target = None
        self.push_axis = self.furthest_along_m = None
        self.brake_release_axis = None
        self.incoming_acceleration_m_s2 = None
        self.acceleration = np.zeros(2)
        self.measured_acceleration = np.zeros(2)
        self.settled_since = None
        self.reverse_handoff = False
        self.complete = False

    @property
    def active(self):
        return self.started is not None

    def check_incoming_command(self, roll_pitch_deg):
        acceleration = 9.81 * math.radians(math.hypot(*roll_pitch_deg))
        limit = self.position_options['max_brake_acceleration_m_s2']
        if acceleration > limit + 1e-9:
            raise PositionHandoffEnvelopeExceeded(acceleration, limit)

    def _unwind_scurve_brake(self, change, desired, elapsed, dt):
        axis = self.brake_release_axis
        current_along = float(self.acceleration @ axis)
        if current_along >= 0.:
            return change
        duration = min(self.options['transition_s'], self.options['scurve_brake_release_s'])
        blend = _quintic_blend(min(1., elapsed/duration))
        initial_along = float(self.initial_acceleration @ axis)
        faster_target = min(0., (1-blend)*initial_along + blend*float(desired @ axis))

        # Keep the ordinary lateral slew. Only the component that removes
        # inherited braking can use the larger combined jerk budget.
        normal_along = float(change @ axis)
        lateral_change = change - normal_along*axis
        release_jerk = max(self.options['max_jerk_m_s3'],
                           self.options['scurve_brake_release_max_jerk_m_s3'])
        release_step = math.sqrt(max(0., (release_jerk*dt)**2
                                     - float(lateral_change @ lateral_change)))
        faster_along = min(faster_target-current_along, release_step)
        return change + max(0., faster_along-normal_along)*axis

    def update(self, *, position, velocity, attitude_rpy, angular_velocity,
               motion_position, motion_velocity, timestamp, motion_time, height,
               incoming_rp_deg=None, allow_hold=True, goal_m=None, settle_before_hold=False,
               push_direction_xy=None):
        vectors = [np.asarray(x, dtype=float) for x in
                   (position, velocity, attitude_rpy, angular_velocity, motion_position, motion_velocity)]
        if any(x.shape != (3,) or not np.isfinite(x).all() for x in vectors):
            raise ValueError('Position handoff requires finite XYZ state and Vicon motion')
        p, v, rpy, rates, mp, mv = vectors
        if not all(math.isfinite(x) for x in (timestamp, motion_time, height)):
            raise ValueError('Position handoff requires finite timestamps and height')
        if abs(timestamp-motion_time) > self.options['max_vicon_skew_s']:
            raise ValueError('Position handoff Vicon reference is stale')
        c, s = math.cos(rpy[2]), math.sin(rpy[2])
        rotation = np.array([[c, s], [-s, c]])  # World to body-yaw.
        decay = 9.81 * np.radians(self.kv)
        max_accel = self.position_options['max_brake_acceleration_m_s2']
        if not self.active:
            direction = None
            if goal_m is not None:
                goal = np.asarray(goal_m, dtype=float)
                if goal.shape != (3,) or not np.isfinite(goal).all():
                    raise ValueError('Position handoff goal requires finite XYZ')
                self.goal = goal.copy()
            elif push_direction_xy is not None:
                direction = np.asarray(push_direction_xy, dtype=float)
                if (direction.shape != (2,) or not np.isfinite(direction).all()
                        or not np.isclose(np.linalg.norm(direction), 1.)):
                    raise ValueError('Position handoff requires a unit XY push direction')
                self.push_axis = direction.copy()
                self.furthest_along_m = float(direction @ mp[:2])
                self.cross_axis = np.array([-direction[1], direction[0]])
                self.cross_target = float(np.dot(self.cross_axis, mp[:2]))
            rp = np.asarray(incoming_rp_deg, dtype=float)
            if rp.shape != (2,) or not np.isfinite(rp).all():
                raise ValueError('Position handoff requires the outgoing roll/pitch command')
            self.incoming_acceleration_m_s2 = 9.81 * math.radians(math.hypot(*rp))
            # A direct capture must proceed even if the previous controller
            # exceeded the acceleration that the capture controller can command.
            if self.incoming_acceleration_m_s2 > max_accel:
                rp = rp * (max_accel / self.incoming_acceleration_m_s2)
            self.initial_acceleration = rotation.T @ (-9.81 * np.radians(rp[::-1]))
            if (self.scurve_brake_release and direction is not None
                    and self.initial_acceleration @ direction < 0.):
                self.brake_release_axis = direction.copy()
            self.acceleration = self.initial_acceleration.copy()
            self.started = timestamp
            self.last_motion_time = motion_time
            self.last_motion_velocity = mv[:2].copy()
            dt = 0.
        else:
            dt = timestamp-self.last_time
            if not 0 < dt <= self.options['max_sample_gap_s']:
                raise ValueError('Position handoff requires fresh continuous state samples')
        elapsed = timestamp-self.started
        motion_dt = motion_time-self.last_motion_time
        if motion_dt < 0 or motion_dt > self.options['max_sample_gap_s']:
            raise ValueError('Position handoff Vicon clock is discontinuous')
        if motion_dt > 0:
            acceleration = (mv[:2]-self.last_motion_velocity)/motion_dt
            alpha = 1-math.exp(-motion_dt/self.options['acceleration_filter_s'])
            self.measured_acceleration += alpha*(acceleration-self.measured_acceleration)
            self.last_motion_time = motion_time
            self.last_motion_velocity = mv[:2].copy()
        along = None if self.push_axis is None else float(self.push_axis @ mp[:2])
        forward_speed = None if self.push_axis is None else float(self.push_axis @ mv[:2])
        if (along is not None and not self.complete and not self.reverse_handoff
                and (elapsed == 0. or motion_dt > 0.)):
            self.furthest_along_m = max(self.furthest_along_m, along)
            if (forward_speed < -REVERSE_HANDOFF_SPEED_M_S
                    or self.furthest_along_m - along >= REVERSE_HANDOFF_DISTANCE_M):
                anchor_xy = self.furthest_along_m*self.push_axis + self.cross_target*self.cross_axis
                self.anchor = np.array([*anchor_xy, height])
                self.reverse_handoff = True

        reference = self.goal if self.goal is not None else self.anchor
        position_error = np.zeros(2) if reference is None else reference[:2]-mp[:2]
        cross_error = (None if self.cross_axis is None else
                       self.cross_target - float(np.dot(self.cross_axis, mp[:2])))
        backtrack = None if along is None else max(0., self.furthest_along_m - along)
        position_gain = decay*self.kp
        if reference is None and cross_error is not None:
            # Resist drift behind the handoff point while allowing forward motion.
            # Project the gains separately to keep lateral error out of this term.
            position_error = self.cross_axis*cross_error + self.push_axis*backtrack
            cross_body = rotation @ self.cross_axis
            push_body = rotation @ self.push_axis
            position_accel_body = (
                cross_body * float(position_gain @ cross_body**2) * cross_error
                + push_body * float(position_gain @ push_body**2) * backtrack)
        else:
            position_accel_body = position_gain*(rotation @ position_error)
        desired = rotation.T @ (position_accel_body - decay*(rotation @ mv[:2]))
        if self.goal is not None:
            # A moderate, critically damped correction keeps the jerk limiter
            # from turning a small endpoint error into repeated overshoot.
            desired = 2.25 * position_error - 3.0 * mv[:2]
            max_accel = min(max_accel, IMPULSE_ENDPOINT_ACCEL_CAP_M_S2)
        norm = np.linalg.norm(desired)
        if norm > max_accel:
            desired *= max_accel/norm
        fraction = min(1., elapsed/self.options['transition_s'])
        blend = _quintic_blend(fraction)
        blended = (1-blend)*self.initial_acceleration + blend*desired
        change = blended-self.acceleration
        limit = self.options['max_jerk_m_s3']*dt
        norm = np.linalg.norm(change)
        if norm > limit and norm > 0:
            change *= limit/norm
        if self.brake_release_axis is not None and fraction < 1.:
            change = self._unwind_scurve_brake(change, desired, elapsed, dt)
        self.acceleration += change
        correction_body = (rotation @ self.acceleration)/decay
        nominal_pr_deg = -self.kv*correction_body
        tilt_error_deg = np.degrees(rpy[:2])
        if self.cross_axis is not None:
            # A stationary craft can need a small trim to hold position.
            # The acceleration and angular-rate limits still apply.
            tilt_error_deg -= nominal_pr_deg[::-1]
        position_tolerance_m = IMPULSE_ENDPOINT_POSITION_TOLERANCE_M if self.goal is not None else .025
        stable = ((allow_hold or settle_before_hold) and fraction == 1.
            and np.linalg.norm(mv[:2]) <= self.options['settle_speed_m_s']
            and (reference is None or np.linalg.norm(position_error) <= position_tolerance_m)
            and np.linalg.norm(tilt_error_deg) <= self.options['settle_tilt_deg']
            and np.linalg.norm(np.degrees(rates[:2])) <= self.options['settle_rate_deg_s']
            and np.linalg.norm(self.measured_acceleration) <= self.options['settle_acceleration_m_s2']
            and np.linalg.norm(self.acceleration) <= self.options['settle_acceleration_m_s2'])
        if not self.complete:
            if self.reverse_handoff:
                self.complete = allow_hold and motion_dt > 0.
            elif stable and motion_dt > 0:
                if self.settled_since is None:
                    self.settled_since = motion_time
                if motion_time-self.settled_since >= self.options['settle_dwell_s']:
                    if self.anchor is None:
                        anchor_xy = mp[:2]+position_error if self.goal is None else self.goal[:2]
                        self.anchor = np.array([*anchor_xy, height])
                    # An initial Vicon dwell can latch the anchor on estimator 3.
                    # A fresh dwell after the switch must confirm the same anchor.
                    self.complete = allow_hold
            elif not stable:
                self.settled_since = None
        # Inverting BOTH P loops makes the effective velocity error independent
        # of the FC's velocity bias. A jump in that bias changes the temporary
        # packet offset, not the desired acceleration or the physical anchor.
        desired_body_velocity = rotation @ v[:2] + correction_body
        if np.any(np.abs(desired_body_velocity) > self.velocity_limit):
            raise ValueError('Position handoff exceeds confirmed FC velocity limits')
        offset = rotation.T @ (desired_body_velocity/self.kp)
        if (self.position_options['max_offset_enabled']
                and np.linalg.norm(offset) > self.position_options['max_offset_m']):
            raise ValueError('Position handoff exceeds maximum position offset')
        target = np.array([*(p[:2]+offset), height])
        self.last_time = timestamp
        status = {'position_handoff_complete': self.complete,
            'position_handoff_elapsed_s': elapsed, 'position_handoff_allow_hold': bool(allow_hold),
            'position_handoff_goal_m': None if self.goal is None else self.goal.tolist(),
            'position_handoff_anchor_m': None if self.anchor is None else self.anchor.tolist(),
            'position_handoff_incoming_acceleration_m_s2': self.incoming_acceleration_m_s2,
            'position_handoff_acceleration_m_s2': self.acceleration.tolist(),
            'position_handoff_measured_acceleration_m_s2': self.measured_acceleration.tolist(),
            'position_handoff_velocity_bias_m_s': (v[:2]-mv[:2]).tolist(),
            'position_handoff_command_m': target.tolist(),
            'position_handoff_nominal_pitch_roll_deg': nominal_pr_deg.tolist(),
            'position_handoff_motion_position_m': mp.tolist(),
            'position_handoff_motion_velocity_m_s': mv.tolist(),
            'position_handoff_motion_time': motion_time}
        if cross_error is not None:
            status['position_handoff_cross_error_m'] = cross_error
            status['position_handoff_backtrack_m'] = backtrack
            status['position_handoff_forward_speed_m_s'] = forward_speed
            status['position_handoff_reverse_handoff'] = self.reverse_handoff
            status['position_handoff_tilt_error_deg'] = tilt_error_deg.tolist()
        return target, status
