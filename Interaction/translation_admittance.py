"""Give FC KID horizontal authority only during the existing translation push."""

import math
import time

from Interaction import fc_kid_active as kid
from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters


def configuration(config):
    options = config.get('level_coast') or {}
    settings = options.get('admittance')
    if options.get('command_mode') != 'admittance':
        return None
    if (config.get('behavior') != 'level_coast' or not isinstance(settings, dict)
            or set(settings) != {'target_mass_g', 'yield_threshold_n'}):
        raise ValueError('translation admittance requires target_mass_g and yield_threshold_n')
    if (options.get('translation_horizontal_only', True) is not True
            or options.get('follow_yaw', False)
            or options.get('push_mass_emulation', False)
            or options.get('push_force_rendering') is not None
            or options.get('direct_pwm_replay') is not None
            or options.get('max_push_acceleration_m_s2') is not None):
        raise ValueError('translation admittance requires fixed yaw and exclusive horizontal push control')
    kid._yield_mass(settings)
    kid._yield_force(settings)
    return dict(settings)


def check_launch(owner):
    kid.check_transport(owner)
    if getattr(owner.args, 'calibrate', False) or not owner.args.log:
        raise ValueError('translation admittance requires a logged interaction flight')


def mission_logs(cf, selected):
    # The existing Pi detector keeps its IMU and position logging rates.
    # The mixer snapshot stays latched after mode=0. Keep it separate so
    # the 50 ms diagnostics never block or get mistaken for the fault sample.
    blocks = kid.log_blocks(cf)
    fast = blocks[kid.GROUP]
    if 'fcKid.yielded' not in fast:
        raise RuntimeError('translation admittance requires FC KID yield telemetry')
    return {**selected, kid.MIX_GROUP: blocks[kid.MIX_GROUP], kid.GROUP: fast}


class TranslationAdmittance:
    def __init__(self, cf, logs, settings):
        self.cf = cf
        self.logs = logs
        self.settings = settings
        self.fallback = False
        self.recover_mixer = False
        self.quiet_since = None
        self.reset_time = None
        self.last_quiet = None
        self.enabled = False
        self.push = False
        self.push_param = kid.XY_PUSH_PARAM
        self.axis_code = 0

    def prepare(self):
        board = kid.verify_board(self.cf)
        if board['fcKid.version'] == kid.ROLL_ONLY_VERSION:
            self.push_param = kid.PUSH_PARAM
        elif board['fcKid.version'] != kid.TRANSLATION_VERSION:
            raise RuntimeError(f'translation admittance requires {kid.TRANSLATION_TAG}')
        confirm_firmware_mode_parameters(self.cf.param, expected={self.push_param: 0})
        kid.configure_yield(self.cf.param, kid._yield_mass(self.settings), self.settings)

    def standby(self):
        self.enabled = True
        self.cf.param.set_value(kid.MODE, '3')
        confirm_firmware_mode_parameters(
            self.cf.param, timeout_s=.25, expected={kid.MODE: 3, self.push_param: 0})

    def sample(self):
        expected_mode = 0 if self.fallback and not self.enabled else 3
        if (int(self.cf.param.get_value(kid.MODE)) != expected_mode
                or int(self.cf.param.get_value(self.push_param)) != (self.axis_code if self.push else 0)):
            raise RuntimeError('FC translation admittance authority changed during the mission')
        row = kid.fresh(self.logs, kid.GROUP)
        allowed = (0, 1, 5) if self.enabled else (0, 5)
        if self.fallback and (row['fcKid.active'] or row['fcKid.phase'] not in allowed):
            raise RuntimeError('Unexpected FC KID activity after position fallback')
        return row

    def handle_abort(self, row, log_event, phase):
        code = row['fcKid.reason']
        reason = {8: 'reserved', 9: 'CoM speed limit', 10: 'angular speed limit'}.get(
            code, kid.STOP_REASONS.get(code, 'unknown'))
        details = {'reason_code': code, 'reason': reason, 'phase': phase,
                   'push': self.push, 'axis_code': self.axis_code, 'sample': dict(row)}
        log_event('Level Coast Admittance Aborted', details)
        kid.LOG.warning('FC KID aborted (%s: %s), phase=%s', code, reason, phase)
        if row.get('fcKid.active') != 0 or code == 4 or code not in kid.STOP_REASONS or code == 8:
            raise RuntimeError(f'Cannot confirm safe position fallback ({code}: {reason})')
        # The firmware latches an abort until mode=0. Never retry the push.
        self.cf.param.set_value(self.push_param, '0')
        self.cf.param.set_value(kid.MODE, '0')
        confirm_firmware_mode_parameters(
            self.cf.param, timeout_s=.04, expected={kid.MODE: 0, self.push_param: 0})
        self.recover_mixer = code == 5 and self.push and phase == 'contact'
        self.reset_time = time.time()
        self.quiet_since = None
        self.enabled = self.push = False
        self.axis_code = 0
        self.fallback = True
        log_event('Level Coast Admittance Disabled', {
            'reason_code': code, 'contact_command': 'position_hold',
            'until': 'verified_standby' if self.recover_mixer else 'mission_end'})

    def recover(self, row, state, hover_ready, log_event):
        """Rebuild standby after a clipped motor request, never resume a failed contact."""
        if not self.recover_mixer or not self.fallback:
            return
        # Only count consecutive, settled hover samples. A new contact while
        # warming up keeps position control for that entire contact.
        now = time.time()
        quiet = (hover_ready and math.hypot(*state['velocity']) < .08
                 and math.hypot(*state['angular_velocity']) < .2
                 and max(map(abs, state['attitude_rpy'][:2])) < math.radians(5)
                 and all(7000 < state['motor_state'][f'motor.m{i}'] < 65535
                         for i in range(1, 5)))
        if not quiet:
            self.quiet_since = None
            return
        stamp = state['time']
        if self.quiet_since is None or not 0 < stamp - self.last_quiet <= .05:
            self.quiet_since = stamp
        self.last_quiet = stamp
        if stamp - self.quiet_since < .1:
            return
        mix, skew = self.logs.get_nearest_group_log_data(kid.MIX_GROUP, now)
        if (not mix or skew is None or not 0 <= skew < .1
                or not self.reset_time < mix['time'] <= now
                or row['fcKid.reason'] != 0 or row['fcKid.active']):
            return
        mass = kid._yield_mass(self.settings)
        threshold = kid._yield_force(self.settings)
        if not self.enabled:
            # mode=0 clears kidRun, but preserves the fault snapshot. Save it
            # before mode=3 clears it. Only range faults 3/4 are retryable.
            if row['fcKid.phase'] != 0 or row['fcKid.yieldN'] != 0 or mix[kid.MASS_PARAM] != 0:
                return
            if (mix['fcKid.mixFault'] not in (3, 4) or not mix['fcKid.faultUs']
                    or mix['fcKid.mixMotor'] not in (1, 2, 3, 4)):
                self.recover_mixer = False
                log_event('Level Coast Admittance Recovery Rejected', {'mixer': mix})
                return
            log_event('Level Coast Admittance Rewarming', {'mixer': mix})
            self.enabled = True
            self.cf.param.set_value(kid.MODE, '3')
            confirm_firmware_mode_parameters(
                self.cf.param, timeout_s=.04, expected={kid.MODE: 3, self.push_param: 0,
                                                       kid.MASS_PARAM: mass, kid.YIELD_PARAM: threshold})
            self.reset_time = time.time()
            return
        if row['fcKid.phase'] != 1:
            return
        if (mix[kid.MASS_PARAM] != mass or kid._fc_float(row['fcKid.yieldN']) != threshold
                or mix['fcKid.mixFault'] != 0 or mix['fcKid.faultUs'] != 0):
            self.recover_mixer = False
            log_event('Level Coast Admittance Recovery Rejected', {'mixer': mix, 'sample': row})
            return
        self.fallback = self.recover_mixer = False
        log_event('Level Coast Admittance Restored', {'sample': row, 'mixer': mix})

    def select_direction(self, direction, yaw):
        """Latch body azimuth on contact. Zero releases, 1..36000 encode centidegrees."""
        if self.push:
            raise RuntimeError('cannot redirect an active push')
        self.axis_code = 0
        if direction is None or not math.isfinite(yaw):
            return False
        x, y = direction
        if not (math.isfinite(x) and math.isfinite(y) and math.hypot(x, y) > 1e-6):
            return False
        angle = math.atan2(y, x) - yaw
        if self.push_param == kid.PUSH_PARAM:
            # Preserve the old gate on deployed v9 boards. Never send them an XY command.
            if math.sin(angle) < math.cos(math.pi / 4) - 1e-12:
                return False
            self.axis_code = 1
        else:
            self.axis_code = 1 + round(math.degrees(angle) * 100) % 36000
        return True

    def begin(self):
        if self.fallback or self.push or not self.axis_code:
            raise RuntimeError('missing or already active push direction')
        self.push = True
        self.cf.param.set_value(self.push_param, str(self.axis_code))
        confirm_firmware_mode_parameters(
            self.cf.param, timeout_s=.15, expected={kid.MODE: 3, self.push_param: self.axis_code})

    def release(self):
        if self.push:
            self.cf.param.set_value(self.push_param, '0')
            confirm_firmware_mode_parameters(
                self.cf.param, timeout_s=.15, expected={kid.MODE: 3, self.push_param: 0})
            self.push = False
            self.axis_code = 0

    def close(self):
        if self.enabled:
            self.cf.param.set_value(self.push_param, '0')
            self.cf.param.set_value(kid.MODE, '0')
            self.enabled = self.push = False
            self.axis_code = 0
