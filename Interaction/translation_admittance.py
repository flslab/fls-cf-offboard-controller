"""Give FC KID horizontal authority only during the existing translation push."""

import math
from threading import Event
import time

from Interaction import fc_kid_active as kid
from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters

YIELD_COUNT = 'fcKid.yieldCnt'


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
        self.retry_warmup = False
        self.warmup_attempts = 0
        self.quiet_since = None
        self.reset_time = None
        self.last_quiet = None
        self.enabled = False
        self.push = False
        self.push_param = kid.XY_PUSH_PARAM
        self.axis_code = 0
        self.yield_count = 0
        self.yielded_before_abort = False

    def prepare(self):
        if kid.verify_board(self.cf).controller != kid.YIELD_CONTROLLER:
            raise RuntimeError('translation admittance requires FC KID yield telemetry')
        params = self.cf.param.toc.toc.get('fcKid', {})
        if 'pushXY' in params:
            self.push_param = kid.XY_PUSH_PARAM
        elif 'push' in params:
            self.push_param = kid.PUSH_PARAM
        else:
            raise RuntimeError('translation admittance requires fcKid.pushXY or fcKid.push')
        if 'yieldCnt' not in params:
            raise RuntimeError('Translation requires FC position hold until Yield (missing fcKid.yieldCnt)')
        confirm_firmware_mode_parameters(self.cf.param, expected={self.push_param: 0, YIELD_COUNT: 0})
        kid.configure_yield(self.cf.param, kid._yield_mass(self.settings), self.settings)

    def standby(self):
        self.enabled = True
        self.cf.param.set_value(kid.MODE, '3')
        confirm_firmware_mode_parameters(
            self.cf.param, timeout_s=.15, expected={
                kid.MODE: 3, self.push_param: 0, kid.MASS_PARAM: kid._yield_mass(self.settings),
                kid.YIELD_PARAM: kid._yield_force(self.settings)})

    def sample(self):
        expected_mode = 3 if self.enabled else 0
        if (int(self.cf.param.get_value(kid.MODE)) != expected_mode
                or int(self.cf.param.get_value(self.push_param)) != (self.axis_code if self.push else 0)):
            raise RuntimeError('FC translation admittance authority changed during the mission')
        row = kid.fresh(self.logs, kid.GROUP)
        allowed = (0, 1, 5) if self.enabled else (0, 5)
        if (self.fallback or not self.enabled) and (
                row['fcKid.active'] or row['fcKid.phase'] not in allowed):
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
        # A timeout during passive warmup is retryable. Never replay a push.
        self.retry_warmup = code == 7 and not self.push and phase != 'contact'
        self.reset_time = time.time()
        self.quiet_since = None
        self.yielded_before_abort = self.push and row.get('fcKid.yielded') == 1
        self.yield_count = 0  # Mode 0 also clears the FC counter.
        self.enabled = self.push = False
        self.axis_code = 0
        self.fallback = True
        log_event('Level Coast Admittance Disabled', {
            'reason_code': code, 'contact_command': 'position_hold',
            'until': 'verified_standby' if self.recover_mixer or self.retry_warmup else 'mission_end'})

    def _settled(self, state, hover_ready, dwell_s):
        quiet = (hover_ready and math.hypot(*state['velocity']) < .08
                 and math.hypot(*state['angular_velocity']) < .2
                 and max(map(abs, state['attitude_rpy'][:2])) < math.radians(5)
                 and all(7000 < state['motor_state'].get(f'motor.m{i}', 0) < 65535
                         for i in range(1, 5)))
        if not quiet:
            self.quiet_since = None
            return False
        stamp = state['time']
        if self.quiet_since is None or not 0 < stamp - self.last_quiet <= .05:
            self.quiet_since = stamp
        self.last_quiet = stamp
        return stamp - self.quiet_since >= dwell_s

    def warmup(self, row, state, hover_ready, log_event):
        """Advance only on fresh hold samples, without blocking the command loop."""
        if self.push or row['fcKid.active'] or (self.fallback and not self.retry_warmup):
            return False
        if not self.enabled:
            # The old fault may still be in flight after confirming mode=0.
            if row['fcKid.phase'] != 0 or row['fcKid.reason'] or row['fcKid.yieldN'] != 0:
                self.quiet_since = None
                return False
        if not self._settled(state, hover_ready, .20):
            return False
        if not self.enabled:
            self.standby()
            self.warmup_attempts += 1
            log_event('Level Coast Admittance Warmup', {
                'attempt': self.warmup_attempts, 'retry': self.retry_warmup})
            return False
        if row['fcKid.phase'] != 1 or row['fcKid.reason']:
            return False
        if kid._fc_float(row['fcKid.yieldN']) != kid._yield_force(self.settings):
            raise RuntimeError('Unexpected FC KID threshold after warmup')
        self.fallback = self.retry_warmup = False
        log_event('Level Coast Admittance Ready', {'attempt': self.warmup_attempts})
        return True

    def recover(self, row, state, hover_ready, log_event):
        """Rebuild standby after a clipped motor request, never resume a failed contact."""
        if not self.recover_mixer or not self.fallback:
            return
        now = time.time()
        if not self._settled(state, hover_ready, .1):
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

    def _read_yield_count(self):
        # The streaming flag clears at release. Read the persistent counter
        # behind the confirmed push=0 write to include even a last-tick Yield.
        param = self.cf.param
        ready = Event()
        reply = []

        def updated(name, value):
            if name == YIELD_COUNT:
                reply.append(value)
                ready.set()

        param.add_update_callback(group='fcKid', name='yieldCnt', cb=updated)
        try:
            param.request_param_update(YIELD_COUNT)
            if not ready.wait(.04):
                raise RuntimeError('Missing FC KID takeover count after release')
            return int(reply[0])
        finally:
            param.remove_update_callback(group='fcKid', name='yieldCnt', cb=updated)

    def release(self):
        """Release the FC push and report whether this contact yielded."""
        if not self.push:
            yielded = self.yielded_before_abort
            self.yielded_before_abort = False
            return yielded
        self.cf.param.set_value(self.push_param, '0')
        confirm_firmware_mode_parameters(
            self.cf.param, timeout_s=.15, expected={kid.MODE: 3, self.push_param: 0})
        self.push = False
        self.axis_code = 0
        count = self._read_yield_count()
        if count == self.yield_count:
            return False
        if count != (self.yield_count + 1) % 65536:
            raise RuntimeError('Unexpected FC KID takeover count after release')
        self.yield_count = count
        return True

    def close(self):
        if self.enabled:
            self.cf.param.set_value(self.push_param, '0')
            self.cf.param.set_value(kid.MODE, '0')
            self.enabled = self.push = False
            self.axis_code = 0
