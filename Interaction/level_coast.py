"""Timed, repeated interaction with selectable contact and release control."""

from copy import deepcopy
import math
import time

import numpy as np

from Interaction.onboard_wrench_interaction_pipeline import OnboardMomentumWrenchPipeline
from Interaction.specific_force_runtime import SpecificForceTelemetry, requested as specific_force_requested
from Interaction.offboard_yaw_damping import (
    DEFAULT_YAW_RATE_DEADBAND_DEG_S, validate_yaw_deadband,
)
from Interaction.potentiometer_force_sensor import (
    PotentiometerContactDetector, PotentiometerReleaseDetector,
)
from Interaction.position_follow import PositionVelocityFollower, validate_position_follow
from Interaction.position_handoff import (
    PositionHandoff, validate_position_handoff, incoming_attitude_command,
    smooth_hover_transition_enabled, FreshAttitudeCommandUnavailable,
    PositionHandoffEnvelopeExceeded, IMPULSE_ENDPOINT_ACCEL_CAP_M_S2,
)
from Interaction.wrench_model_calibration import (
    DEFAULT_CALIBRATION_PATH, apply_detection_calibration,
)
from Interaction.initial_y_motion import InitialYMotion, validate_initial_motion
from Interaction.push_force_rendering import (
    configuration as push_force_configuration, send as send_push_force,
)
from Interaction.direct_pwm_replay import configuration as pwm_replay_configuration, send as send_pwm_replay
from Interaction.translation_admittance import configuration as admittance_configuration

# Historical name: delay before the selected contact/coast command policy.
# Keep the fixed position hold during this interval; 0.0 switches immediately.
DETECTION_TO_ORI_DELAY_S = 0.0

# Keep the confirmed FC endpoint hold while waiting for synchronized inputs.
HANDOFF_INPUT_WAIT_S = .10
SCURVE_CAPTURE_DIRECTION_MIN_SPEED_M_S = .03


def _number(value, name, *, positive=False):
    result = float(value)
    if not math.isfinite(result) or (result <= 0 if positive else result < 0):
        raise ValueError(f'{name} must be finite and {"positive" if positive else "non-negative"}')
    return result


def resolve_command_modes(options):
    """Share phase selection and validation with grounded PID preparation."""
    contact = options.get('command_mode', 'orientation')
    modes = {'command_mode': contact,
             'coast_command_mode': options.get(
                 'coast_command_mode', 'position' if contact == 'admittance' else contact)}
    for name, value in modes.items():
        choices = (('orientation', 'position', 'scurve') if name == 'coast_command_mode'
                   else ('orientation', 'position', 'admittance'))
        if value not in choices:
            raise ValueError(f'level_coast.{name} must be one of {choices}')
    return modes


def validate_level_coast(config, *, sensor_available):
    """Validate this opt-in behavior before any flight commands are sent."""
    options = dict(config.get('level_coast') or {})
    specific_force_requested({'Interaction': {'config': config}})
    options.update(resolve_command_modes(options))
    admittance_configuration(config)
    if 'push_force_rendering' in options:
        options['push_force_rendering'] = push_force_configuration(options)
    if options.get('direct_pwm_replay') is not None:
        options['direct_pwm_replay'] = pwm_replay_configuration(config, options.get('push_force_rendering'))
    from Interaction.estimator_hover_live import requested
    requested({'Interaction': {'config': config}})
    if 'ram_trace' in options:
        from Interaction.estimator_ram_trace import validate_interaction_trace
        options['ram_trace'] = validate_interaction_trace(options['ram_trace'], options['coast_command_mode'])
    options['estimator_switch_at'] = options.get('estimator_switch_at', 'release')
    if options['estimator_switch_at'] not in ('detect', 'release', 'never'):
        raise ValueError('level_coast.estimator_switch_at must be detect, release or never')
    options['coasting_enabled'] = options.get('coasting_enabled', True)
    if type(options['coasting_enabled']) is not bool:
        raise ValueError('level_coast.coasting_enabled must be boolean')
    if type(options.get('roll_diagnostics', False)) is not bool:
        raise ValueError('level_coast.roll_diagnostics must be boolean')
    if options.get('roll_diagnostics') and options['coast_command_mode'] != 'scurve':
        raise ValueError('roll_diagnostics requires scurve coasting')
    options['position_control'] = validate_position_follow(options.get('position_control', {}))
    if 'max_push_acceleration_m_s2' in options:
        options['max_push_acceleration_m_s2'] = _number(
            options['max_push_acceleration_m_s2'], 'level_coast.max_push_acceleration_m_s2', positive=True)
    options['position_handoff'] = validate_position_handoff(options.get('position_handoff', {}))
    options['smooth_hover_transition'] = smooth_hover_transition_enabled(options)
    options['initial_motion'] = validate_initial_motion(options.get('initial_motion', {}))
    if 'detector' in options:
        raise ValueError('level_coast.detector was removed; use config.detection_method')
    detector = config.get('detection_method', 'potentiometer')
    if detector not in ('vel', 'model', 'potentiometer'):
        raise ValueError('level_coast detection_method must be vel, model or potentiometer')
    wrench = config.get('wrench_interaction') or {}
    if wrench.get('state_source') != 'onboard':
        raise ValueError('level_coast requires onboard state logging')
    if wrench.get('shadow_mode', True):
        raise ValueError('level_coast requires wrench_interaction.shadow_mode: false')
    scurve = options['coast_command_mode'] == 'scurve'
    brake = wrench.get('firmware_auto_brake') or {}
    if scurve:
        profile = brake.get('analytic_profile') or {}
        if (brake.get('enabled') is not True or brake.get('mode') != 'scurve'
                or brake.get('command_mode') != 'attitude'
                or profile.get('shape') != 'velocity_scurve'
                or profile.get('execution') != 'attitude'
                or profile.get('feedback') != 'unified_vicon15'
                or profile.get('handoff') != 'curve_endpoint_forward'):
            raise ValueError('scurve coast requires the enabled velocity_scurve attitude firmware profile '
                             'with unified_vicon15 feedback and curve_endpoint_forward handoff')
        if brake.get('hold_gate', False) is not False:
            raise ValueError('scurve coast requires firmware_auto_brake.hold_gate: false')
    elif brake.get('enabled', False):
        raise ValueError('level_coast requires firmware_auto_brake.enabled: false')
    if (wrench.get('contact_attitude_shadow_enabled', False)
            or (wrench.get('post_release_estimator_control') or {}).get('enabled', False)):
        raise ValueError('level_coast cannot share a Pi release/EKF experiment')
    if detector == 'potentiometer' and not sensor_available:
        raise ValueError('level_coast potentiometer detection requires --sense')
    if detector == 'potentiometer':
        _potentiometer_detectors(config)
    options['duration_s'] = _number(config['duration'], 'duration', positive=True)
    options['detection_to_ori_delay_s'] = _number(
        DETECTION_TO_ORI_DELAY_S, 'DETECTION_TO_ORI_DELAY_S')
    options['grace_s'] = _number(config.get('grace_time', .5), 'grace_time')
    options['grace_start'] = options.get('grace_start', 'speed_threshold')
    if options['grace_start'] not in ('speed_threshold', 'release'):
        raise ValueError('level_coast.grace_start must be speed_threshold or release')
    options['follow_yaw'] = options.get('follow_yaw', False)
    if type(options['follow_yaw']) is not bool:
        raise ValueError('level_coast.follow_yaw must be boolean')
    options['yaw_rate_damping'] = options.get('yaw_rate_damping', False)
    if type(options['yaw_rate_damping']) is not bool:
        raise ValueError('level_coast.yaw_rate_damping must be boolean')
    if options['yaw_rate_damping'] and options['follow_yaw']:
        raise ValueError('yaw_rate_damping and follow_yaw cannot both be enabled')
    options['yaw_rate_deadband_deg_s'] = validate_yaw_deadband(
        options.get('yaw_rate_deadband_deg_s', DEFAULT_YAW_RATE_DEADBAND_DEG_S))
    options['stop_speed_m_s'] = _number(
        options.get('stop_speed_m_s', .03), 'stop_speed_m_s', positive=True)
    options['detection_method'] = detector
    velocity = dict(options.get('velocity') or {})
    for key, default, positive in (
            ('onset_speed_m_s', .10, True), ('release_speed_m_s', .08, True),
            ('onset_dwell_s', .03, False), ('release_dwell_s', .05, False),
            ('max_sample_gap_s', .10, True)):
        velocity[key] = _number(velocity.get(key, default), key, positive=positive)
    if velocity['release_speed_m_s'] >= velocity['onset_speed_m_s']:
        raise ValueError('velocity release speed must be below onset speed')
    options['velocity'] = velocity
    if (detector == 'vel' and options['initial_motion']['enabled']
            and options['initial_motion']['speed_m_s'] >= velocity['onset_speed_m_s']):
        raise ValueError('initial_motion speed must stay below the velocity onset threshold')
    return options


def _potentiometer_detectors(config):
    virtual = config.get('virtual_object') or {}
    contact = virtual.get('contact_detection') or {}
    release = virtual.get('release_behavior') or {}
    contact_force = _number(contact.get('force_threshold_n', .18), 'force_threshold_n', positive=True)
    unloaded_force = _number(release.get('unloaded_force_n', .17), 'unloaded_force_n')
    if unloaded_force >= contact_force:
        raise ValueError('potentiometer unloaded force must be below contact threshold')
    contact_detector = PotentiometerContactDetector(
        contact_force, contact.get('onset_dwell_s', .03),
        release.get('max_sample_gap_s', .15))
    release_keys = ('force_drop_n', 'decrease_rate_n_s', 'unloaded_dwell_s',
                    'max_sample_gap_s', 'candidate_stall_timeout_s', 'candidate_lead_drop_n')
    release_detector = PotentiometerReleaseDetector(
        unloaded_force_n=unloaded_force,
        **{k: release[k] for k in release_keys if k in release})
    return contact_detector, release_detector


class VelocityContactDetector:
    """Legacy speed-threshold meaning, with continuous onset/release dwell."""

    def __init__(self, *, onset_speed_m_s, release_speed_m_s,
                 onset_dwell_s, release_dwell_s, max_sample_gap_s):
        # Reuse unloaded-baseline/onset continuity rather than accepting the
        # residual approach velocity immediately after rearming.
        self.onset = PotentiometerContactDetector(
            onset_speed_m_s, onset_dwell_s, max_sample_gap_s)
        self.release_speed = release_speed_m_s
        self.release_dwell = release_dwell_s
        self.max_gap = max_sample_gap_s
        self.reset()

    def reset(self):
        self.onset.reset()
        self.active = False
        self.release_since = None
        self.last_time = None

    def update(self, speed, timestamp, enabled):
        if not enabled:
            self.reset()
            return False, False
        if self.last_time is not None and (
                timestamp <= self.last_time or timestamp - self.last_time > self.max_gap):
            self.release_since = None
        self.last_time = timestamp
        if not self.active:
            started = self.onset.update(speed, timestamp).started
            self.active = started
            return started, False
        if speed < self.release_speed:
            if self.release_since is None:
                self.release_since = timestamp
            if timestamp - self.release_since >= self.release_dwell:
                self.active = False
                return False, True
        else:
            self.release_since = None
        return False, False


class LevelCoastCycle:
    """Selectable grace timing; release-based rearming can interrupt coast."""

    def __init__(self, position, stop_speed_m_s, grace_s, grace_start='speed_threshold',
                 detection_to_ori_delay_s=0., *, coast_command_mode='orientation',
                 coasting_enabled=True, position_handoff_enabled=False):
        self.hold_position = np.asarray(position, dtype=float).copy()
        self.stop_speed = stop_speed_m_s
        self.grace_s = grace_s
        self.phase = 'prepare'
        self.grace_started = None
        self.grace_start = grace_start
        self.detection_to_ori_delay_s = _number(detection_to_ori_delay_s, 'detection_to_ori_delay_s')
        self.detected_at = None
        self.delay_pending = False
        self.coast_command_mode = coast_command_mode
        self.coasting_enabled = coasting_enabled
        self.position_handoff_enabled = position_handoff_enabled and coasting_enabled
        self.interaction_direction_xy = None
        self.interaction_direction_source = None

    def _lock_interaction_direction(self, direction, source, velocity):
        # Reset on every accepted onset, including a coast preemption. Never
        # redefine the axis from the decaying/lateral velocity during coast.
        self.interaction_direction_xy = None
        self.interaction_direction_source = None
        for candidate, candidate_source in ((direction, source), (velocity, 'onset_velocity')):
            if candidate is None:
                continue
            candidate = np.asarray(candidate, dtype=float)
            if candidate.shape not in ((2,), (3,)) or not np.all(np.isfinite(candidate)):
                continue
            norm = float(np.linalg.norm(candidate[:2]))
            if norm > 1e-9:
                self.interaction_direction_xy = candidate[:2].copy() / norm
                self.interaction_direction_source = candidate_source
                break

    def stop_status(self, velocity):
        xy_speed = float(np.linalg.norm(velocity[:2]))
        projected = (None if self.interaction_direction_xy is None
                     else float(np.asarray(velocity)[:2] @ self.interaction_direction_xy))
        directional = self.coast_command_mode == 'orientation'
        metric = ('interaction_projection' if directional and projected is not None
                  else 'xy_norm_no_direction' if directional else 'xy_norm')
        return {
            'interaction_direction_xy': (None if self.interaction_direction_xy is None
                                         else self.interaction_direction_xy.tolist()),
            'interaction_direction_source': self.interaction_direction_source,
            'interaction_velocity_m_s': projected,
            'stop_speed_metric': ('detector_release' if not self.coasting_enabled else
                                  'firmware_curve_completion' if self.coast_command_mode == 'scurve' else metric),
            'stop_speed_value_m_s': projected if metric == 'interaction_projection' else xy_speed,
        }

    @property
    def level(self):
        return self.phase in ('contact', 'coast') and not self.delay_pending

    def grace_expired(self, now):
        return self.grace_started is not None and now - self.grace_started >= self.grace_s

    def detection_enabled(self, now):
        return self.phase in ('ready', 'contact') or (
            self.grace_start == 'release' and self.phase in ('coast', 'capture', 'grace')
            and not self.delay_pending and self.grace_expired(now))

    def skip_scurve(self, position, now):
        """A low-speed refusal starts position control, not curve completion."""
        if self.phase != 'coast' or self.coast_command_mode != 'scurve':
            raise RuntimeError('S-curve can only be skipped during its coast phase')
        self.delay_pending = False
        if self.position_handoff_enabled:
            self.phase = 'capture'
        else:
            # Preserve the commanded flight height and capture the current XY,
            # never the old pre-push hover point or a fabricated curve endpoint.
            self.hold_position[:2] = np.asarray(position)[:2]
            if self.grace_start == 'speed_threshold':
                self.grace_started = now
            self.phase = ('ready' if self.grace_start == 'release'
                          and self.grace_expired(now) else 'grace')

    def update(self, position, velocity, now, *, armed=False, started=False, released=False,
               interaction_direction=None, interaction_direction_source=None,
               stop_velocity=None, curve_completed=False, curve_hold_position=None,
               capture_completed=False, capture_hold_position=None, retain_hold=False):
        previous = self.phase
        handoff_velocity = velocity if stop_velocity is None else stop_velocity
        delay_finished = (self.delay_pending
            and now - self.detected_at >= self.detection_to_ori_delay_s)
        if delay_finished:
            self.delay_pending = False
        if self.phase == 'prepare' and armed:
            self.phase = 'ready'
        elif self.phase != 'contact' and self.detection_enabled(now) and started:
            if self.phase in ('coast', 'capture') and self.detection_to_ori_delay_s > 0:
                # Coast has no current position target. Hold here for the new
                # delay instead of pulling back toward the previous interaction.
                self.hold_position[:2] = np.asarray(position)[:2]
            self.phase = 'contact'
            self.grace_started = None
            self.detected_at = now
            self.delay_pending = self.detection_to_ori_delay_s > 0
            self._lock_interaction_direction(interaction_direction, interaction_direction_source, velocity)
        elif self.phase == 'contact' and released:
            if retain_hold or not self.coasting_enabled:
                # All detectors expose their confirmed end as released. For
                # velocity detection this requires its low-speed dwell, not
                # merely a force release or the coast stop-speed threshold.
                if not retain_hold:
                    self.hold_position[:2] = np.asarray(position)[:2]
                self.delay_pending = False
                self.grace_started = now
                self.phase = ('ready' if self.grace_start == 'release'
                              and self.grace_expired(now) else 'grace')
                return previous != self.phase
            self.phase = 'coast'
            if self.grace_start == 'release':
                self.grace_started = now
        # Legacy coast can capture hold immediately at low speed; S-curve
        # coast must instead receive its explicit terminal completion.
        complete = (curve_completed if self.coast_command_mode == 'scurve' else
                    self.stop_status(handoff_velocity)['stop_speed_value_m_s'] < self.stop_speed)
        if (self.phase == 'coast' and not self.delay_pending and not delay_finished and complete):
            if self.position_handoff_enabled:
                self.phase = 'capture'
                return previous != self.phase
            hold = position if curve_hold_position is None else curve_hold_position
            if self.coast_command_mode == 'scurve' and curve_hold_position is not None:
                self.hold_position[:] = np.asarray(hold)
            else:
                self.hold_position[:2] = np.asarray(hold)[:2]
            if self.grace_start == 'speed_threshold':
                self.grace_started = now
            self.phase = ('ready' if self.grace_start == 'release'
                          and self.grace_expired(now) else 'grace')
        elif self.phase == 'capture' and capture_completed:
            self.hold_position[:] = np.asarray(capture_hold_position)
            if self.grace_start == 'speed_threshold':
                self.grace_started = now
            self.phase = ('ready' if self.grace_start == 'release'
                          and self.grace_expired(now) else 'grace')
        elif self.phase == 'grace' and self.grace_expired(now):
            self.phase = 'ready' if self.grace_start == 'release' else 'prepare'
        return previous != self.phase


def _fresh_state(owner, state, now, safety):
    """Use the same state, motor freshness and measured boundary limits."""
    from Interaction.interactions import StaleLocalizationError
    max_age = safety.get('max_state_age_s', safety['max_frame_age_s'])
    if state is None or not -0.5 <= now - state['time'] <= max_age:
        raise StaleLocalizationError('Level coast requires fresh synchronized onboard state')
    enforce_skew = safety['enforce_state_group_skew']
    skews = [state['position_skew_s'], state['angular_rate_skew_s']]
    if state['yaw_control_skew_s'] is not None:
        skews.append(state['yaw_control_skew_s'])
    if enforce_skew and any(
            v is None or not math.isfinite(v) or v > safety.get('max_state_group_skew_s', .03)
            for v in skews):
        raise StaleLocalizationError('Level coast onboard state groups are unsynchronized')
    owner.check_interaction_boundary(state['position'])
    motor = state['motor_state']
    pwm = [motor.get(f'motor.m{i}') for i in range(1, 5)]
    voltage = motor.get('pm.vbat')
    age = now - motor.get('time', -math.inf)
    skew = state['motor_skew_s']
    available = (OnboardMomentumWrenchPipeline.motor_data_available(pwm)
                 and isinstance(voltage, (int, float))
                 and math.isfinite(voltage) and voltage > 0
                 and -.5 <= age <= safety['max_motor_age_s']
                 and (not enforce_skew or (skew is not None and math.isfinite(skew)
                      and 0 <= skew <= safety.get('max_motor_state_skew_s', .03))))
    if safety['require_motor_data'] and not available:
        raise RuntimeError('Fresh, state-synchronized motor PWM and battery data are required')
    return (pwm, voltage) if available else (None, None)


def run_level_coast(owner, config):
    """Run within the existing controller lifecycle and safety-aware sleep."""
    # Import lazily: interactions owns the reusable handoff/arming helpers and
    # dispatches here, while this module's state machine stays independently testable.
    from Interaction.interactions import (
        InitialContactArmingGate, StaleLocalizationError, ViconMotionUnavailable,
        potentiometer_release_direction, reset_pid_integrators_without_ack,
    )
    options = validate_level_coast(
        config, sensor_available=getattr(owner, 'force_sensor', None) is not None)
    admittance = None
    if options['command_mode'] == 'admittance':
        admittance = getattr(owner.cf, '_translation_admittance', None)
        if admittance is None or admittance.settings != options['admittance']:
            raise RuntimeError('FC translation admittance was not configured before takeoff')
    admittance_contact = False
    vicon_missing_since = None
    warmup_deadline = None
    push_force = options.get('push_force_rendering')
    if push_force is not None and getattr(owner.cf, '_push_force_rendering', None) != push_force:
        raise RuntimeError('FC push rendering was not configured before takeoff')
    pwm_replay = None
    if options.get('direct_pwm_replay') is not None:
        pwm_replay = getattr(owner.cf, '_direct_pwm_replay', None)
        if pwm_replay is None or pwm_replay.settings != options['direct_pwm_replay']:
            raise RuntimeError('FC direct PWM replay was not configured before takeoff')
        pwm_replay.reset()
    scurve_mode = options['coast_command_mode'] == 'scurve'
    scurve_coast = scurve_mode and options['coasting_enabled']
    switch_estimators = scurve_mode and options['estimator_switch_at'] != 'never'
    handoff_enabled = (options['coasting_enabled'] and options['smooth_hover_transition']
                       and options['position_handoff']['enabled'])
    from Interaction.impulse_stop import (
        IMPULSE_EDGE_WAIT_S, IMPULSE_MAX_SAMPLE_GAP_S, ImpulseStop,
        configuration as impulse_stop_configuration,
    )
    impulse_options = impulse_stop_configuration(owner.mission)
    mass_emulation = options.get('push_mass_emulation', False)
    if mass_emulation and impulse_options is None:
        raise ValueError('push_mass_emulation requires an impulse stop mission')
    inertial_motion = mass_emulation and options['command_mode'] == 'position'
    push_limit = options.get('max_push_acceleration_m_s2') if inertial_motion else None
    settle_before_estimator_restore = (
        switch_estimators and handoff_enabled and options['command_mode'] in ('position', 'admittance')
        and impulse_options is None
    )
    impulse_stop = ImpulseStop(impulse_options, IMPULSE_MAX_SAMPLE_GAP_S) if impulse_options is not None else None
    impulse_release_sample = None
    impulse_capture_goal = None
    firmware_position_capture = False
    curve = selector = None
    hover_xy = getattr(owner.cf, '_estimator_hover_xy', None)
    if options.get('estimator_hover_xy', False) and hover_xy is None:
        raise RuntimeError('estimator hover XY was not prepared before takeoff')
    if scurve_mode:
        selector = getattr(owner.cf, '_level_coast_estimator_selector', None)
        if not getattr(selector, 'prepared', False):
            raise RuntimeError('S-curve estimator was not prepared before takeoff')
    if scurve_coast:
        from Interaction.level_coast_scurve import FirmwareSCurveCoast
        curve = FirmwareSCurveCoast(owner, selector, defer_estimator_restore=handoff_enabled)
        owner._firmware_brake_active = True
    yaw_guard = getattr(owner.cf, '_offboard_yaw_damping_guard', None)
    if options['yaw_rate_damping'] and not getattr(yaw_guard, 'prepared', False):
        raise RuntimeError('offboard yaw damping was not prepared before takeoff')
    yaw_ready = not options['yaw_rate_damping']
    position_pid = getattr(owner.cf, '_offboard_position_pid', None)
    position_follower = None
    if handoff_enabled or 'position' in (options['command_mode'], options['coast_command_mode']):
        if not getattr(position_pid, 'prepared', False):
            raise RuntimeError('position-follow PID was not prepared before takeoff')
        position_follower = PositionVelocityFollower(
            position_pid.parameters, options['position_control'], push_acceleration_limit=push_limit)
    handoff = (PositionHandoff(
        position_pid.parameters, options['position_control'], options['position_handoff'],
        scurve_brake_release=scurve_coast and settle_before_estimator_restore,
    ) if handoff_enabled else None)
    handoff_restore_requested = False
    handoff_restore_ready_since = None
    handoff_input_wait_started = None
    handoff_envelope_waiting = False
    scurve_capture_axis = None
    calibrated_config = apply_detection_calibration(
        deepcopy(config['wrench_interaction']), owner.drone_id,
        config.get('wrench_calibration_file', DEFAULT_CALIBRATION_PATH))
    if options['detection_method'] != 'model':
        calibrated_config['force_estimator'] = 'momentum'
    pipeline = OnboardMomentumWrenchPipeline(calibrated_config)
    imu_reader = (SpecificForceTelemetry(pipeline.config)
                  if pipeline.force_estimator == 'specific_force' else None)
    imu_wait_since = None
    safety = pipeline.config['safety']
    gate = InitialContactArmingGate(**pipeline.config['initial_contact_arming'])
    target = owner.mission['drones'][owner.drone_id]['target']
    nominal = np.asarray(target[:3], dtype=float)
    # Position packets take an absolute angle in degrees. Level/coast packets
    # instead take a yaw rate, which always remains zero.
    yaw = None if options['follow_yaw'] else 0.
    owner.check_interaction_boundary(nominal)
    initial_motion = InitialYMotion(nominal, options['initial_motion'],
        y_max=None if owner.bounds is None else owner.bounds['y_max'])
    initial_motion_status = {}
    cycle = LevelCoastCycle(nominal, options['stop_speed_m_s'], options['grace_s'],
                            options['grace_start'], options['detection_to_ori_delay_s'],
                            coast_command_mode=options['coast_command_mode'],
                            coasting_enabled=options['coasting_enabled'],
                            position_handoff_enabled=handoff_enabled)
    position_command = nominal.copy()
    position_status = {}
    command_mode = 'position_hold'
    velocity_detector = VelocityContactDetector(**options['velocity'])
    pot_contact, pot_release = (_potentiometer_detectors(config)
        if options['detection_method'] == 'potentiometer' else (None, None))
    rate = _number(owner.ctrl_rate, 'ctrl_rate', positive=True)
    dt = 1 / rate
    last_state_time = None
    last_sensor_time = None
    start = None
    detection_was_enabled = False
    startup_deadline = time.monotonic() + safety['startup_timeout_s']
    owner.log_manager.add_log_entry('configs', {
        'behavior': 'level_coast', **options,
        'wrench_interaction_profile': config.get('wrench_interaction_profile'),
        'wrench_interaction': deepcopy(pipeline.config),
        'wrench_detection_calibration': calibrated_config.get('wrench_detection_calibration'),
        'velocity_source': 'crazyflie_state_estimate',
        'handoff_velocity_source': (
            'crazyflie_state_estimate' if not options['coasting_enabled'] and options['detection_method'] == 'vel'
            else None if not options['coasting_enabled']
            else 'firmware_curve_endpoint' if scurve_coast else 'vicon_position_kf'),
        'handoff_condition': (
            'velocity_release_threshold' if not options['coasting_enabled'] and options['detection_method'] == 'vel'
            else 'confirmed_release' if not options['coasting_enabled']
            else 'curve_complete' if scurve_coast else 'velocity_threshold'),
        'vicon_velocity_age_limit_s': (options['position_handoff']['max_vicon_skew_s']
                                       if inertial_motion else None),
        'position_motion_velocity_source': 'vicon_position_kf',
        'position_pid_velocity_source': 'crazyflie_state_estimate',
    }, name='Level Coast Config')

    capture_status = {}

    def capture_target(state, motion_position, motion_velocity, motion_time,
                       sample_now, incoming=None):
        nonlocal handoff_restore_ready_since, capture_status
        # IMU pairing and position control run on independent streams. A state
        # consumed while waiting for IMU must not advance capture twice when
        # the matching detector sample arrives on a later loop.
        if handoff.active and state['time'] == handoff.last_time:
            return position_command, capture_status
        allow_hold = selector is None or not switch_estimators
        if selector is not None and handoff_restore_requested and selector.ready(sample_now):
            if handoff_restore_ready_since is None:
                handoff_restore_ready_since = state['time']
            since_ack = state['time'] - handoff_restore_ready_since
            allow_hold = (since_ack > 0. if handoff.reverse_handoff else
                          since_ack >= options['position_handoff']['max_sample_gap_s'])
        previous_anchor = handoff.anchor
        target, capture_status = handoff.update(
            position=state['position'], velocity=state['velocity'],
            attitude_rpy=state['attitude_rpy'], angular_velocity=state['angular_velocity'],
            motion_position=motion_position, motion_velocity=motion_velocity,
            timestamp=state['time'], motion_time=motion_time, height=nominal[2],
            incoming_rp_deg=incoming, allow_hold=allow_hold, goal_m=impulse_capture_goal,
            settle_before_hold=settle_before_estimator_restore and not handoff_restore_requested,
            push_direction_xy=scurve_capture_axis)
        if handoff.anchor is not None and handoff.anchor is not previous_anchor:
            owner.check_interaction_boundary(handoff.anchor)
        owner.check_interaction_boundary(target)
        return target, capture_status

    def send():
        nonlocal handoff_restore_requested
        if firmware_position_capture or (curve is not None and curve.active):
            # An LL packet would stop the firmware's curve/terminal hold.
            return
        if handoff is not None and handoff.active:
            sent_at = time.time()
            if any(not -.02 <= sent_at-stamp <= options['position_handoff']['max_command_age_s']
                   for stamp in (handoff.last_time, handoff.last_motion_time)):
                raise StaleLocalizationError('Position capture/hover state is stale at command send')
        if command_mode in ('position_follow', 'position_capture') or (handoff is not None and handoff.active):
            owner.lo_commander.send_position_setpoint(*position_command, yaw)
            if (handoff is not None and handoff.active and switch_estimators
                    and selector is not None and not handoff_restore_requested
                    and (not settle_before_estimator_restore or handoff.anchor is not None)):
                # Send the compensated setpoint before requesting a new state view.
                details = {'requested_estimator': 2, 'reason': 'position_capture_active'}
                if settle_before_estimator_restore:
                    details.update(
                        reason='position_capture_settled_on_estimator_3',
                        hold_position_m=handoff.anchor.tolist(),
                        vicon_motion_time=handoff.last_motion_time,
                    )
                    if handoff.reverse_handoff:
                        details.update(
                            reason='position_capture_reverse_handoff',
                            forward_speed_m_s=capture_status['position_handoff_forward_speed_m_s'],
                            backtrack_m=capture_status['position_handoff_backtrack_m'],
                        )
                selector.request(False, time.monotonic())
                handoff_restore_requested = True
                owner._log_event('Level Coast Estimator Changed', details)
        elif command_mode == 'firmware_push_render':
            send_push_force(owner.cf, cycle.interaction_direction_xy, nominal[2])
        elif command_mode == 'firmware_direct_pwm':
            replay_command = pwm_replay.command(time.monotonic())
            if replay_command is None:
                owner.lo_commander.send_zdistance_setpoint(0., 0., 0., nominal[2])
            else:
                send_pwm_replay(owner.cf, cycle.interaction_direction_xy, nominal[2], *replay_command)
        elif command_mode == 'firmware_admittance':
            owner.lo_commander.send_position_setpoint(*cycle.hold_position, yaw)
            if not admittance.push:
                admittance.begin()
        elif command_mode == 'level_zdistance':
            owner.lo_commander.send_zdistance_setpoint(0., 0., 0., float(nominal[2]))
        elif yaw is not None:
            owner.lo_commander.send_position_setpoint(*cycle.hold_position, yaw)

    def reset_detectors(timestamp):
        model_time = (pipeline._last_timestamp if imu_reader is not None else timestamp)
        pipeline.detector.translation.reset(model_time)
        velocity_detector.reset()
        if pot_contact is not None:
            pot_contact.reset()
            pot_release.disarm()

    def verified_hover(state, now):
        """Require independent motion evidence before starting the FC bias fit."""
        nonlocal vicon_missing_since
        if cycle.phase not in ('prepare', 'ready', 'grace') or command_mode != 'position_hold':
            return False
        try:
            position, velocity, _, _ = owner._vicon_motion_reference_for_onboard_state(
                state, max_time_skew_s=options['position_handoff']['max_vicon_skew_s'])
        except ViconMotionUnavailable:
            if vicon_missing_since is None:
                vicon_missing_since = now
            if now - vicon_missing_since >= safety['max_frame_age_s']:
                raise
            return False
        vicon_missing_since = None
        return (np.linalg.norm(position - cycle.hold_position) < .10
                and np.linalg.norm(velocity) < .08
                and (selector is None or selector.ready(now)))

    try:
        if admittance is not None:
            send()
        print('[interaction] startup', flush=True)
        while start is None or time.monotonic() - start < options['duration_s']:
            owner._safe_sleep(0.)  # Sticky battery and operator abort checks.
            now = time.time()
            state = owner._get_synchronized_onboard_wrench_state()
            try:
                pwm, voltage = _fresh_state(owner, state, now, safety)
            except StaleLocalizationError:
                if last_state_time is not None or time.monotonic() >= startup_deadline:
                    raise
                send()
                owner._safe_sleep(dt)
                continue
            if last_state_time is not None and state['time'] <= last_state_time:
                if state['time'] < last_state_time:
                    raise StaleLocalizationError('Level coast state clock moved backwards')
                send()  # A duplicate can refresh the command, never a detector/timer.
                owner._safe_sleep(dt)
                continue
            imu_inputs = {}
            if imu_reader is not None:
                imu_inputs = imu_reader.read(owner.log_manager, state, now)
                if imu_inputs is None:
                    # Wait briefly for independently delivered matching IMU;
                    # refresh commands but never advance contact/release time.
                    if imu_wait_since is None:
                        imu_wait_since = time.monotonic()
                    timeout = (safety['startup_timeout_s'] if last_state_time is None
                               else imu_reader.config['max_sample_age_s'])
                    if time.monotonic() - imu_wait_since >= timeout:
                        raise StaleLocalizationError('specific_force requires fresh synchronized MODEL_IMU')
                    if handoff is not None and handoff.active:
                        sample_now = time.monotonic()
                        if selector is not None:
                            selector.ready(sample_now)
                        motion_position, motion_velocity, motion_time, _ = (
                            owner._vicon_motion_reference_for_onboard_state(
                                state, max_time_skew_s=options['position_handoff']['max_vicon_skew_s']))
                        position_command, position_status = capture_target(
                            state, motion_position, motion_velocity, motion_time, sample_now)
                        owner._log_event('Level Coast Capture Refreshed During IMU Wait', {
                            'state_time': state['time'], 'motion_time': motion_time,
                            **position_status})
                    send()
                    owner._safe_sleep(dt)
                    continue
                imu_wait_since = None
            last_state_time = state['time']
            if options['follow_yaw']:
                yaw = math.degrees(float(state['attitude_rpy'][2]))
                if not math.isfinite(yaw):
                    raise StaleLocalizationError('Level coast requires a finite onboard yaw')
            sample_now = time.monotonic()
            if selector is not None:
                selector.ready(sample_now)  # Check pending-switch failures on every sample.
            admittance_sample = admittance.sample() if admittance is not None else None
            if (admittance_sample is not None and admittance.enabled
                    and admittance_sample['fcKid.phase'] == 5):
                admittance.handle_abort(admittance_sample, owner._log_event, cycle.phase)
                admittance_contact = False
                if command_mode == 'firmware_admittance':
                    command_mode = 'position_hold'
            waiting_for_kid = admittance is not None and (start is None or admittance.retry_warmup)
            settled = verified_hover(state, sample_now) if waiting_for_kid else False
            admittance_ready = (admittance is None or (
                not waiting_for_kid and admittance.enabled and not admittance.fallback
                and admittance_sample['fcKid.phase'] == 1 and not admittance_sample['fcKid.active']
                and not admittance_sample['fcKid.reason']))
            enabled = cycle.detection_enabled(sample_now)
            if cycle.phase != 'contact':
                enabled = enabled and admittance_ready
            if enabled and not detection_was_enabled:
                # Clear the projected-release latch and discard all evidence
                # collected before grace expired. Do not count the blind gap.
                if options['grace_start'] == 'release' and cycle.grace_started is not None:
                    reset_detectors(state['time'])
                owner._log_event('Level Coast Detection Rearmed', {
                    'phase': cycle.phase, 'grace_start': options['grace_start'],
                })
                if cycle.phase == 'coast':
                    print('[interaction] coast: detection ready', flush=True)
            detection_was_enabled = enabled
            pipeline.detector.translation.enabled = (
                options['detection_method'] == 'model' and enabled)
            output = pipeline.update(
                position=state['position'], velocity=state['velocity'],
                attitude_rpy=state['attitude_rpy'], angular_velocity=state['angular_velocity'],
                motor_pwm=pwm, battery_voltage=voltage,
                timestamp=imu_inputs.get('imu_timestamp', state['time']),
                yaw_control_command=state['yaw_control_command'], **imu_inputs)
            if not output.calibrated:
                send()
                owner._safe_sleep(dt)
                continue
            if waiting_for_kid:
                # The startup timeout for telemetry remains independent. Bound
                # the entire initial fit and its retries, not each new attempt.
                if start is None:
                    if warmup_deadline is None:
                        warmup_deadline = sample_now + max(
                            safety['startup_timeout_s'], pipeline.config['bias_calibration_timeout_s'])
                    if sample_now >= warmup_deadline:
                        raise RuntimeError('FC translation admittance did not reach standby')
                admittance_ready = admittance.warmup(
                    admittance_sample, state, settled, owner._log_event)
                if start is None and not admittance_ready:
                    send()
                    owner._safe_sleep(dt)
                    continue
            if start is None:
                start = time.monotonic()
                owner._log_event('Level Coast Started', options)
                print('[interaction] prepare', flush=True)
            if cycle.phase == 'prepare':
                arming_velocity = state['velocity']
                arming_time = state['time']
                if handoff is not None and handoff.active:
                    # After compensated hover, FC velocity bias must not keep
                    # an actually stationary LightBender permanently disarmed.
                    _, arming_velocity, arming_time, _ = owner._vicon_motion_reference_for_onboard_state(
                        state, max_time_skew_s=options['position_handoff']['max_vicon_skew_s'])
                gate.update(arming_velocity, arming_time)
                if gate.armed and not yaw_ready:
                    yaw_ready = yaw_guard.request_enable(state['angular_velocity'][2])
                    if yaw_ready:
                        owner._log_event('Level Coast Yaw Damping Enabled', {})
                        print('[interaction] yaw damping enabled', flush=True)
            hover_ready = (hover_xy.update(cycle.hold_position, can_begin=gate.armed,
                                          now=sample_now) if hover_xy is not None else True)
            yaw_status = (yaw_guard.update(state['angular_velocity'][2])
                          if options['yaw_rate_damping'] and yaw_ready else {})
            started = released = False
            # Optional sensing remains diagnostic for model/velocity detection.
            sensor = (owner._force_sensor_log_fields(output.estimate, now)
                      if getattr(owner, 'force_sensor', None) is not None else {})
            if options['detection_method'] == 'model' and output.contacts is not None:
                started = output.contacts.translation.started
                released = output.contacts.translation.ended
            elif options['detection_method'] == 'vel':
                started, released = velocity_detector.update(
                    float(np.linalg.norm(state['velocity'][:2])), state['time'], enabled)
            elif options['detection_method'] == 'potentiometer':
                if not sensor.get('force_sensor_fresh'):
                    raise RuntimeError('Level coast requires fresh potentiometer samples')
                sensor_time = sensor.get('force_sensor_sample_monotonic_time')
                if sensor_time is None:
                    sensor_time = sensor['force_sensor_sample_time']
                if last_sensor_time is not None and sensor_time < last_sensor_time:
                    raise RuntimeError('Level coast potentiometer clock moved backwards')
                if sensor_time != last_sensor_time:
                    last_sensor_time = sensor_time
                    force = float(sensor['force_sensor_compression_force_N'])
                    if cycle.phase == 'contact':
                        released = pot_release.update(force, sensor_time).released
                    elif enabled:
                        decision = pot_contact.update(force, sensor_time)
                        started = decision.started
                        if started:
                            pot_release.arm(force, sensor_time, peak_force_n=decision.peak_force_n)
            previous = cycle.phase
            was_level = cycle.level
            previous_command_mode = command_mode
            previous_position_status = position_status
            direction = direction_source = None
            if started:
                if options['detection_method'] == 'potentiometer':
                    direction, direction_source = potentiometer_release_direction(
                        sensor.get('force_sensor_external_force_N', np.zeros(3)), state['velocity'])
                elif options['detection_method'] == 'model':
                    decision = output.contacts.translation
                    direction = decision.release_direction
                    direction_source = 'model_' + (decision.release_direction_source or 'force')
                    if direction is None:
                        direction = output.estimate.external_force
                # Velocity detection uses the cycle's onset-velocity fallback.
            # Start the command delay after evaluating the detector, not before
            # potentially expensive model/sensor work at the start of the loop.
            # Keep onboard velocity for detection, direction locking and FC PID
            # compensation. Use checked Vicon KF for motion policy and handoff.
            stop_velocity = None
            motion_position = None
            vicon_time = None
            stop_reference = {'stop_velocity_source': 'crazyflie_state_estimate'}
            position_motion = options['command_mode'] in ('position', 'admittance') and (
                started or (cycle.phase == 'contact'
                            and (options['coasting_enabled'] or not released)))
            legacy_coast_motion = (options['coasting_enabled'] and not scurve_mode
                                   and cycle.phase in ('contact', 'coast'))
            vicon_unavailable = None
            if handoff is not None and (cycle.phase in ('coast', 'capture') or handoff.active):
                try:
                    motion_position, stop_velocity, vicon_time, vicon_skew = (
                        owner._vicon_motion_reference_for_onboard_state(
                            state, max_time_skew_s=options['position_handoff']['max_vicon_skew_s']))
                except ViconMotionUnavailable as error:
                    if (curve is None or not curve.active or cycle.phase != 'coast'
                            or handoff.active or started):
                        raise
                    # Firmware owns braking and its localization watchdog.
                    vicon_unavailable = error
                    stop_reference['vicon_motion_unavailable'] = str(error)
                else:
                    stop_reference = {'stop_velocity_source': 'vicon_position_kf',
                        'stop_velocity_m_s': stop_velocity.tolist(), 'stop_velocity_time': vicon_time,
                        'stop_velocity_state_skew_s': vicon_skew}
            elif position_motion or legacy_coast_motion:
                if inertial_motion and position_motion:
                    motion_position, stop_velocity, vicon_time, vicon_skew = (
                        owner._vicon_motion_reference_for_onboard_state(
                            state, max_time_skew_s=options['position_handoff']['max_vicon_skew_s']))
                else:
                    stop_velocity, vicon_time, vicon_skew = (
                        owner._vicon_velocity_reference_for_onboard_state(
                            state, max_time_skew_s=None))
                stop_reference = {
                    'stop_velocity_source': 'vicon_position_kf',
                    'stop_velocity_m_s': stop_velocity.tolist(),
                    'stop_velocity_time': vicon_time,
                    'stop_velocity_state_skew_s': vicon_skew,
                }
            sample_now = time.monotonic()
            curve_completed = curve.poll(sample_now) if curve is not None else False
            firmware_capture_done = (curve_completed and curve.distance_controlled
                                     and curve.endpoint_tracking)
            impulse_correction = None
            if firmware_capture_done and handoff is not None and cycle.phase == 'coast' and not started:
                if vicon_unavailable is None:
                    impulse_correction = curve.position_correction(
                        state['position'], motion_position, float(nominal[2]), time.time())
                if impulse_correction is None:
                    if sample_now - curve.hold_confirmed_at < IMPULSE_EDGE_WAIT_S:
                        # Keep the FC hold while a matching capture packet arrives.
                        curve_completed = firmware_capture_done = False
                    else:
                        owner._log_event('Impulse Position Correction Skipped', {
                            'reason': ('vicon_unavailable' if vicon_unavailable is not None
                                       else 'firmware_endpoint_telemetry_unavailable'),
                            'session_id': curve.session, 'sequence': curve.sequence})
                elif impulse_correction['remaining_distance_m'] > 0.:
                    firmware_capture_done = False
            curve_capture_incoming = None
            if (curve_completed and not firmware_capture_done
                    and handoff is not None and not handoff.active
                    and cycle.phase == 'coast' and not started):
                try:
                    if vicon_unavailable is not None:
                        raise vicon_unavailable
                    curve_capture_incoming = incoming_attitude_command(
                        owner.log_manager, state['time'], time.time(),
                        options['position_handoff']['max_command_age_s'],
                        state_cf_timestamp_ms=state.get('cf_timestamp_ms'))
                    if curve.distance_controlled:
                        incoming_accel = 9.81 * math.radians(math.hypot(*curve_capture_incoming))
                        if incoming_accel > IMPULSE_ENDPOINT_ACCEL_CAP_M_S2:
                            raise FreshAttitudeCommandUnavailable('Waiting for the impulse endpoint attitude to settle')
                    else:
                        handoff.check_incoming_command(curve_capture_incoming)
                except PositionHandoffEnvelopeExceeded as error:
                    if not handoff_envelope_waiting:
                        owner._log_event('Level Coast Capture Waiting For Attitude Envelope', {
                            'reason': str(error), 'warning_only': True,
                            'incoming_roll_pitch_deg': list(curve_capture_incoming),
                            'incoming_acceleration_m_s2': error.acceleration,
                            'max_brake_acceleration_m_s2': error.limit,
                            'control_owner': 'firmware_endpoint_hold'})
                        print(f'[interaction] warning: {error} ({error.acceleration:.2f} > '
                              f'{error.limit:.2f} m/s^2), keeping firmware hold', flush=True)
                    handoff_envelope_waiting = True
                    # Stay in coast so the FC keeps ownership and contact detection can continue.
                    curve_completed = False
                    curve_capture_incoming = None
                except (FreshAttitudeCommandUnavailable, ViconMotionUnavailable) as error:
                    waiting_for_vicon = isinstance(error, ViconMotionUnavailable)
                    timeout = (.30 if curve.distance_controlled and not waiting_for_vicon
                               else HANDOFF_INPUT_WAIT_S)
                    waiting_now = time.monotonic()
                    if handoff_input_wait_started is None:
                        handoff_input_wait_started = waiting_now
                        missing_input = 'Vicon' if waiting_for_vicon else 'Command'
                        owner._log_event(f'Level Coast Capture Waiting For {missing_input}', {
                            'timeout_s': timeout, 'reason': str(error),
                            'max_command_age_s': options['position_handoff']['max_command_age_s'],
                            'max_vicon_skew_s': options['position_handoff']['max_vicon_skew_s'],
                            'control_owner': 'firmware_endpoint_hold'})
                    if waiting_now-handoff_input_wait_started >= timeout:
                        raise
                    # Do not cancel the FC hold, switch estimator, or emit an
                    # LL packet. Retry from freshly checked state next loop.
                    owner._safe_sleep(dt)
                    continue
                else:
                    handoff_envelope_waiting = False
                handoff_input_wait_started = None
            # A Pi correction uses the Vicon goal; firmware-only holds keep the
            # acknowledged FC setpoint.
            curve_hold = (curve.hold_notice['hold_position_m']
                          if curve_completed and options['smooth_hover_transition'] else None)
            if curve_hold is not None and curve.distance_controlled:
                if impulse_correction is not None and not firmware_capture_done:
                    impulse_capture_goal = impulse_correction['goal_m']
                    owner.check_interaction_boundary(impulse_capture_goal)
                    owner._log_event('Impulse Position Correction Started', impulse_correction)
                else:
                    impulse_capture_goal = curve_hold
            retain_hold = False
            admittance_status = {}
            if admittance is not None and previous == 'contact' and released:
                # release() confirms push=0 and clears the body axis. Keep the
                # latched direction and the actual takeover result in the log.
                axis_code = admittance.axis_code if admittance_contact else None
                yielded = admittance.release()
                admittance_status = {'fc_kid_axis_code': axis_code, 'fc_kid_yielded': yielded}
                # Yield gates control during contact. A valid release can still
                # need S-curve braking even when the position PID kept control.
                retain_hold = not yielded and not (scurve_coast and admittance_contact)
                if retain_hold:
                    owner._log_event('Level Coast Hold Retained', {
                        'reason': 'no_yield' if admittance_contact else 'admittance_unavailable',
                        'hold_position_m': cycle.hold_position.tolist()})
                admittance_contact = False
            changed = cycle.update(
                state['position'], state['velocity'], sample_now,
                armed=gate.armed and yaw_ready and hover_ready and admittance_ready,
                started=started, released=released, retain_hold=retain_hold,
                interaction_direction=direction, interaction_direction_source=direction_source,
                stop_velocity=stop_velocity, curve_completed=curve_completed,
                curve_hold_position=curve_hold)
            if admittance is not None and changed:
                if cycle.phase == 'contact':
                    admittance_contact = not admittance.fallback and admittance.select_direction(
                        cycle.interaction_direction_xy, float(state['attitude_rpy'][2]))
                    admittance_status['fc_kid_axis_code'] = admittance.axis_code if admittance_contact else None
                    if not admittance_contact:
                        owner._log_event('Level Coast Admittance Skipped', {
                            'reason': ('admittance_disabled' if admittance.fallback else
                                       'outside_body_positive_y' if admittance.push_param == 'fcKid.push'
                                       else 'invalid_push_direction'),
                            'interaction_direction_xy': cycle.stop_status(state['velocity'])[
                                'interaction_direction_xy'],
                        })
                    if previous in ('coast', 'capture'):
                        cycle.hold_position[:2] = state['position'][:2]
            if firmware_capture_done and cycle.phase == 'capture':
                details = {'coast_command_mode': 'scurve', 'capture_owner': 'firmware',
                           'hold_position_m': curve_hold,
                           'firmware_capture_us_mod32': curve.hold_notice['firmware_hold_us_mod32']}
                owner._log_event('Level Coast Position Capture Started', details)
                cycle.update(state['position'], state['velocity'], sample_now,
                             capture_completed=True, capture_hold_position=curve_hold)
                firmware_position_capture = True
                owner._log_event('Level Coast Position Capture Completed', details)
            if impulse_stop is not None:
                if changed and cycle.phase == 'contact':
                    impulse_stop.begin()
                    impulse_release_sample = None
                    if inertial_motion and cycle.interaction_direction_xy is not None:
                        impulse_stop.start_motion(
                            motion_position, stop_velocity, cycle.interaction_direction_xy)
                if cycle.phase == 'contact' or (previous == 'contact' and released):
                    imu_time = imu_inputs.get('imu_timestamp')
                    if pipeline.last_impulse_ready:
                        impulse_stop.sample(imu_time, output.estimate.external_force)
                    if released:
                        impulse_release_sample = imu_time
            # Calibration and arming have completed before the first ready
            # sample. Only this initial ready interval may move the reference.
            # Accepted contact permanently retires it, including delayed contact.
            old_motion_state = initial_motion.state
            initial_target, initial_motion_status = initial_motion.update(cycle.phase, state['time'])
            if initial_target is not None:
                owner.check_interaction_boundary(initial_target)
                cycle.hold_position[:] = initial_target
            if initial_motion.state != old_motion_state:
                owner._log_event('Level Coast Initial Motion ' +
                    ('Started' if initial_motion.state == 'moving' else 'Finished'),
                    {**initial_motion_status, 'hold_position_m': cycle.hold_position.tolist()})
            if options.get('ram_trace') is not None:
                from Interaction.estimator_ram_trace import interaction_step
                interaction_step(owner, cycle.phase, released)
            if selector is not None:
                if changed and cycle.phase == 'contact':
                    if curve is not None and curve.active:
                        curve.cancel()
                    # A new contact can preempt a curve that still uses 3.
                    # Release-based selection must restore 2 for this contact,
                    # even while an older switch/restore is awaiting its reply.
                    if switch_estimators:
                        use_contact_estimator = options['estimator_switch_at'] == 'detect'
                        selector.request(use_contact_estimator, sample_now)
                        owner._log_event('Level Coast Estimator Changed', {
                            'requested_estimator': 3 if use_contact_estimator else 2,
                            'reason': 'confirmed_contact',
                            'estimator_switch_at': options['estimator_switch_at']})
                        print(f'[interaction] estimator: {3 if use_contact_estimator else 2} (detect)', flush=True)
                elif (switch_estimators and changed and previous == 'contact'
                      and (retain_hold or not options['coasting_enabled'])):
                    # Issue the hold packet in this same iteration. Restore the
                    # default estimator asynchronously, without adding a coast
                    # interval or waiting to start position control.
                    selector.request(False, sample_now)
                    owner._log_event('Level Coast Estimator Changed', {
                        'requested_estimator': 2, 'reason': 'direct_position_hold',
                        'estimator_switch_at': options['estimator_switch_at']})
                elif changed and cycle.phase == 'coast' and options['estimator_switch_at'] == 'release':
                    selector.request(True, sample_now)
                    owner._log_event('Level Coast Estimator Changed', {
                        'requested_estimator': 3, 'reason': 'confirmed_release',
                        'estimator_switch_at': options['estimator_switch_at']})
                    print('[interaction] estimator: 3 (release)', flush=True)
                elif curve_completed and cycle.phase != 'coast':
                    curve.cancel()
                    if switch_estimators and not handoff_enabled:
                        owner._log_event('Level Coast Estimator Changed', {
                            'confirmed_estimator': 2, 'reason': 'curve_complete'})
            if changed and cycle.phase == 'contact' and handoff is not None:
                firmware_position_capture = False
                impulse_capture_goal = None
                handoff.reset()
                handoff_restore_requested = False
                handoff_restore_ready_since = None
                handoff_input_wait_started = None
                handoff_envelope_waiting = False
                scurve_capture_axis = None
            if (curve is not None and cycle.phase == 'coast' and cycle.level
                    and not curve.active and selector.ready(sample_now)):
                # The event time is this confirmed release/dispatch epoch;
                # Arduino ID is optional metadata for vel/model detectors.
                release_options = {}
                if settle_before_estimator_restore:
                    # The firmware brakes the measured release motion. Lock that
                    # direction even if a new force detection points elsewhere.
                    scurve_capture_axis = cycle.interaction_direction_xy
                    if stop_velocity is not None:
                        release_speed = np.linalg.norm(stop_velocity[:2])
                        if release_speed >= SCURVE_CAPTURE_DIRECTION_MIN_SPEED_M_S:
                            scurve_capture_axis = stop_velocity[:2] / release_speed
                if impulse_stop is not None:
                    request = impulse_stop.request(cycle.interaction_direction_xy, state['position'],
                                                   owner.bounds, impulse_release_sample)
                    if request is None:
                        owner._log_event('Impulse Stop Unavailable', {'reason': 'incomplete_kid_impulse'})
                    elif request['stop_limit_m'] <= 0:
                        raise RuntimeError('No boundary clearance for impulse stop')
                    else:
                        release_options['impulse_request'] = request
                accepted = curve.begin(height=nominal[2], release_monotonic_s=time.monotonic(),
                                       sample_id=sensor.get('force_sensor_arduino_time_ms', 0),
                                       velocity_xy=state['velocity'][:2],
                                       **release_options)
                if accepted is False:
                    # Waiting for the ACK/rejection log can outlive this loop's
                    # original sample. Capture from fresh state, keeping the
                    # same localization, boundary and operator-abort checks.
                    owner._safe_sleep(0.)
                    now = time.time()
                    state = owner._get_synchronized_onboard_wrench_state()
                    _fresh_state(owner, state, now, safety)
                    if state['time'] < last_state_time:
                        raise StaleLocalizationError('Level coast state clock moved backwards')
                    last_state_time = state['time']
                    sample_now = time.monotonic()
                    motion_position = stop_velocity = None
                    stop_reference = {'stop_velocity_source': 'crazyflie_state_estimate'}
                    if options['follow_yaw']:
                        yaw = math.degrees(float(state['attitude_rpy'][2]))
                        if not math.isfinite(yaw):
                            raise StaleLocalizationError('Level coast requires a finite onboard yaw')
                    cycle.skip_scurve(state['position'], sample_now)
                    changed = True
                    if handoff is None:
                        position_command = cycle.hold_position.copy()
                        if switch_estimators:
                            selector.request(False, sample_now)
                    owner._log_event('Level Coast S-Curve Skipped', {
                        'reason': 'release_speed_below_firmware_minimum',
                        'next_command_mode': 'position_capture' if handoff is not None else 'position_hold',
                        'hold_position_m': (None if handoff is not None else cycle.hold_position.tolist()),
                    })
                    print('[interaction] s-curve skipped: low release speed -> position control', flush=True)
            stop_status = cycle.stop_status(
                state['velocity'] if stop_velocity is None else stop_velocity)
            stop_status.update(stop_reference)
            stop_status['onboard_stop_speed_value_m_s'] = (
                cycle.stop_status(state['velocity'])['stop_speed_value_m_s'])
            # Legacy attitude authority follows the transmitted command. The
            # S-curve starts only after its selected estimator request is confirmed.
            selected_mode = options['coast_command_mode' if cycle.phase == 'coast' else 'command_mode']
            command_mode = 'position_hold'
            if curve is not None and curve.active:
                command_mode = 'firmware_scurve'
            elif cycle.level:
                if selected_mode == 'admittance':
                    if admittance_contact:
                        command_mode = 'firmware_admittance'
                else:
                    command_mode = 'position_follow' if selected_mode == 'position' else 'level_zdistance'
            if (push_force is not None and cycle.phase == 'contact' and cycle.level
                    and cycle.interaction_direction_xy is not None):
                command_mode = 'firmware_direct_pwm' if pwm_replay is not None else 'firmware_push_render'
            position_status = {}
            if position_follower is not None:
                # A release can reach hold in the same sample: capture according
                # to the selected coast policy, even if no coast packet was sent.
                capture_position = (was_level and not cycle.level
                    and cycle.phase in ('grace', 'ready')
                    and options['coasting_enabled']
                    and options['smooth_hover_transition']
                    and not handoff_enabled
                    and options['coast_command_mode'] == 'position')
                if command_mode == 'position_follow' or capture_position:
                    if stop_velocity is None:
                        raise StaleLocalizationError('Position following requires checked Vicon velocity')
                    reference = None
                    assist = None
                    if inertial_motion and cycle.phase == 'contact':
                        imu_time = imu_inputs.get('imu_timestamp')
                        reference = impulse_stop.motion_reference(imu_time)
                        if reference is not None:
                            owner.check_interaction_boundary((*reference[0], nominal[2]))
                            if push_limit is not None:
                                assist = impulse_stop.motion_assist_acceleration(
                                    imu_time, config['wrench_interaction']['mass'])
                    position_command, position_status = position_follower.target(
                        state['position'], state['velocity'], state['attitude_rpy'][2],
                        state['time'], cycle.phase if cycle.level else 'coast', nominal[2],
                        capture=capture_position, motion_velocity=stop_velocity,
                        motion_position=motion_position, motion_reference=reference,
                        push_assist_acceleration=assist)
                    position_status['position_motion_velocity_source'] = 'vicon_position_kf'
                    position_status['position_pid_velocity_source'] = 'crazyflie_state_estimate'
                    if inertial_motion and cycle.phase == 'contact':
                        position_status['position_inertial_reference_active'] = reference is not None
                    owner.check_interaction_boundary(position_command)
                    if not cycle.level:
                        # Freeze the Vicon stop projection with the onboard
                        # velocity-PID compensation offset applied.
                        cycle.hold_position[:] = position_command
                if command_mode != 'position_follow':
                    position_follower.reset()
            if handoff is not None and (cycle.phase == 'capture' or handoff.active):
                if motion_position is None:
                    motion_position, stop_velocity, vicon_time, vicon_skew = (
                        owner._vicon_motion_reference_for_onboard_state(
                            state, max_time_skew_s=options['position_handoff']['max_vicon_skew_s']))
                    stop_status.update(cycle.stop_status(stop_velocity))
                    stop_status.update({'stop_velocity_source': 'vicon_position_kf',
                        'stop_velocity_m_s': stop_velocity.tolist(), 'stop_velocity_time': vicon_time,
                        'stop_velocity_state_skew_s': vicon_skew})
                incoming = None
                if not handoff.active:
                    # PB has an exact outgoing target; OB explicitly commands
                    # level. FC-owned S-curve requires fresh command telemetry.
                    if previous_command_mode == 'position_follow' and previous_position_status:
                        incoming = previous_position_status['position_nominal_pitch_roll_deg'][::-1]
                    elif previous_command_mode == 'level_zdistance':
                        incoming = [0., 0.]
                    elif curve_capture_incoming is not None:
                        incoming = curve_capture_incoming
                    else:
                        incoming = incoming_attitude_command(owner.log_manager, state['time'], time.time(),
                            options['position_handoff']['max_command_age_s'],
                            state_cf_timestamp_ms=state.get('cf_timestamp_ms'))
                    details = {
                        'coast_command_mode': options['coast_command_mode'],
                        'incoming_roll_pitch_deg': list(incoming),
                    }
                    if scurve_capture_axis is not None:
                        details['capture_direction_xy'] = scurve_capture_axis.tolist()
                    owner._log_event('Level Coast Position Capture Started', details)
                position_command, position_status = capture_target(
                    state, motion_position, stop_velocity, vicon_time, sample_now, incoming)
                if handoff.complete and cycle.phase == 'capture':
                    owner.check_interaction_boundary(handoff.anchor)
                    changed = cycle.update(state['position'], state['velocity'], sample_now,
                        capture_completed=True, capture_hold_position=handoff.anchor) or changed
                    owner._log_event('Level Coast Position Capture Completed', position_status)
                command_mode = 'position_hold' if handoff.complete else 'position_capture'
            if not scurve_mode:
                owner._set_contact_pid_attitude_authority(command_mode == 'level_zdistance')
            owner._translation_high_level_active = (
                firmware_position_capture or command_mode == 'firmware_scurve')
            if pwm_replay is not None:
                if command_mode == 'firmware_direct_pwm':
                    if previous_command_mode != command_mode:
                        pwm_replay.reset()
                    direction_xy = cycle.interaction_direction_xy
                    pwm_replay.update(now=sample_now, sample_time=imu_inputs.get('imu_timestamp'),
                                      age_s=imu_reader.diagnostics.get('imu_age_s', math.inf),
                                      force_n=float(output.estimate.external_force[:2] @ direction_xy),
                                      direction=direction_xy, yaw=float(state['attitude_rpy'][2]),
                                      valid=pipeline.last_impulse_ready and not output.estimate.measurement_rejected)
                elif previous_command_mode == 'firmware_direct_pwm':
                    pwm_replay.reset()
            if (previous_command_mode == 'level_zdistance' and command_mode != 'level_zdistance'
                    and position_follower is None and not scurve_coast):
                # Mixed/position runs already have zero XY I gains for the whole
                # flight. Preserve the legacy reset for orientation-only runs.
                reset_pid_integrators_without_ack(owner.cf, ('posCtlPid.resetI', 'velCtlPid.resetI'))
            if changed:
                if cycle.phase == 'prepare':
                    gate.reset(after_interaction=True)
                    reset_detectors(state['time'])
                owner._log_event('Level Coast Phase Changed', {
                    'previous': previous, 'phase': cycle.phase, 'released': released,
                    'xy_speed_m_s': float(np.linalg.norm(state['velocity'][:2])),
                    **stop_status, **admittance_status,
                    'elapsed_s': time.monotonic() - start,
                    'hold_position_m': cycle.hold_position.tolist(),
                    'grace_start': options['grace_start'],
                    'coasting_enabled': options['coasting_enabled'],
                    'command_mode': command_mode,
                    'coast_preempted': previous == 'coast' and cycle.phase == 'contact',
                    'capture_preempted': previous == 'capture' and cycle.phase == 'contact',
                })
                print(f'[interaction] {previous} -> {cycle.phase}', flush=True)
            if started and cycle.delay_pending:
                print(f'[interaction] pos delay: {cycle.detection_to_ori_delay_s:g}s', flush=True)
            if previous_command_mode != command_mode:
                owner._log_event('Level Coast Command Mode Changed', {
                    'previous_command_mode': previous_command_mode,
                    'command_mode': command_mode,
                    'phase': cycle.phase,
                    'detection_to_ori_delay_s': cycle.detection_to_ori_delay_s,
                    'since_detection_s': (None if cycle.detected_at is None
                                          else sample_now - cycle.detected_at),
                })
                labels = {'position_hold': 'hold', 'position_follow': 'pos',
                          'level_zdistance': 'ori', 'firmware_push_render': 'force render',
                          'firmware_direct_pwm': 'direct PWM replay',
                          'firmware_admittance': 'admittance',
                          'firmware_scurve': 's-curve', 'position_capture': 'capture'}
                print(f'[interaction] cmd: {labels[previous_command_mode]} -> {labels[command_mode]}', flush=True)
            if released:
                detection_was_enabled = False  # Also rearm when grace is zero.
            send()
            if admittance is not None and admittance.recover_mixer:
                # A completed reverse handoff can still be oscillating.
                settled = (cycle.phase in ('prepare', 'ready')
                           and verified_hover(state, sample_now))
                if settled and handoff is not None and handoff.active:
                    settled = (handoff.complete and handoff.anchor is not None
                               and np.linalg.norm(motion_position[:2] - handoff.anchor[:2]) <= .025
                               and np.linalg.norm(stop_velocity[:2]) < .08)
                admittance.recover(admittance_sample, state, settled, owner._log_event)
            owner.log_manager.add_log_entry('wrench_observer', {
                'time': now, 'behavior': 'level_coast', 'phase': cycle.phase,
                'state_time': state['time'], 'position_m': state['position'].tolist(),
                'velocity_m_s': state['velocity'].tolist(),
                **stop_status, **admittance_status,
                'external_force_N': output.estimate.external_force.tolist(),
                'force_estimator': pipeline.force_estimator,
                'force_estimator_ready': pipeline.last_impulse_ready,
                'force_bias_N': pipeline.force_bias.tolist(),
                **pipeline.force_filter_diagnostics,
                **(imu_reader.diagnostics if imu_reader is not None else {}),
                'contact_started': started, 'release_confirmed': released,
                'detection_enabled': enabled,
                'detection_to_ori_delay_s': cycle.detection_to_ori_delay_s,
                'ori_delay_pending': cycle.delay_pending,
                'grace_start': options['grace_start'],
                'grace_elapsed_s': (None if cycle.grace_started is None
                                    else sample_now - cycle.grace_started),
                'command_mode': command_mode,
                'scurve_active': curve is not None and curve.active,
                'firmware_position_capture': firmware_position_capture,
                'scurve_endpoint_received': curve is not None and curve.hold_notice is not None,
                'estimator_switch_at': options['estimator_switch_at'] if scurve_mode else None,
                'coasting_enabled': options['coasting_enabled'],
                'yaw_target_deg': None if command_mode in ('level_zdistance', 'firmware_direct_pwm') else yaw,
                'yaw_rate_target_deg_s': 0. if command_mode in (
                    'level_zdistance', 'firmware_push_render', 'firmware_direct_pwm') else None,
                **(pwm_replay.diagnostics() if pwm_replay is not None else {}),
                **position_status,
                **initial_motion_status,
                'yaw_rate_damping': options['yaw_rate_damping'],
                'yaw_rate_damping_active': options['yaw_rate_damping'] and yaw_ready,
                **yaw_status,
                'effective_yaw_rate_target_deg_s': (
                    0. if options['yaw_rate_damping'] and yaw_ready else None),
                **sensor,
            })
            owner._safe_sleep(dt)
        owner._log_event('Level Coast Duration Completed', {
            'phase': cycle.phase, 'duration_s': options['duration_s'],
            'elapsed_s': time.monotonic() - start,
        })
        print('[interaction] done', flush=True)
    finally:
        if pwm_replay is not None:
            pwm_replay.reset()
        try:
            if admittance is not None:
                admittance.close()
        finally:
            try:
                if curve is not None:
                    curve.cancel()
            finally:
                try:
                    if selector is not None:
                        selector.close()
                finally:
                    if options['yaw_rate_damping']:
                        yaw_guard.finish()
                    owner._set_contact_pid_attitude_authority(False)
