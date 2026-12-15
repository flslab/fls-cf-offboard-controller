"""Give FC KID horizontal authority only during the existing translation push."""

import math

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
    # Use the 2 ms FC KID block for the force trace and yield timing.
    fast = kid.log_blocks(cf)[kid.GROUP]
    if 'fcKid.yielded' not in fast:
        raise RuntimeError('translation admittance requires FC KID yield telemetry')
    return {**selected, kid.GROUP: fast}


class TranslationAdmittance:
    def __init__(self, cf, logs, settings):
        self.cf = cf
        self.logs = logs
        self.settings = settings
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
        if (int(self.cf.param.get_value(kid.MODE)) != 3
                or int(self.cf.param.get_value(self.push_param)) != (self.axis_code if self.push else 0)):
            raise RuntimeError('FC translation admittance authority changed during the mission')
        row = kid.fresh(self.logs, kid.GROUP)
        if row['fcKid.phase'] == 5:
            code = row['fcKid.reason']
            raise RuntimeError(f'FC KID admittance aborted ({code}: {kid.STOP_REASONS.get(code, "unknown")})')
        return row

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
        if self.push or not self.axis_code:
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
