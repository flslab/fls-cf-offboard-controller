"""Pi force loop for opt-in 356 g direct-roll PWM replay."""

import math
import struct
from bisect import bisect_right

from cflib.crtp.crtpstack import CRTPPacket, CRTPPort

from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters


VIRTUAL_MASS_KG = .356
SOURCE_MASS_KG = .178
MAX_THRUST_N = .607
MAX_FORCE_AGE_S = .040
MAX_RATIO_PER_NM = 1. / .045
MAX_TRIM_NM = .015
MAX_FORWARD_ALIGNMENT = math.sin(math.radians(10.))
_COMMAND = struct.Struct('<BffffHH')
_COMMAND_TYPE = 12

# Projected LB12 KID samples from Dec 10 16:38:45, including the logged rise
# before contact confirmation. The simulator used linear interpolation and
# clipped the signed projection to zero for its unilateral contact profile.
# Source log SHA-256: c1db4c5ee5f774b07638d82034f85833213f1e012db5e43e94c79312c73f5f7a.
_PROFILES = {
    'slide10_push1': (
        (0, -.00431521163033), (20, .211255013929), (30, .660676328394),
        (50, .399978436539), (60, .311960749015), (80, .21831486162),
        (90, .230154293088), (110, .353361240819), (120, .391976105366),
        (140, .573559816699), (150, .655923329762), (170, .831061464924),
        (191, .837414441651), (200, .725160731568), (220, .388615247536),
        (230, .169968547885), (250, -.0569363293937),
    ),
    'slide10_push2': (
        (0, -.00752695408627), (20, .0978971929484), (30, .886771432437),
        (50, .652542408905), (70, .417890012465), (80, .346560291975),
        (100, .422224142358), (110, .48256731593), (132, .569236605328),
        (150, .686058211595), (162, .807958349868), (170, .880109790265),
        (192, .97940411847), (200, .937478779604), (220, .669045018574),
        (242, .130211288925), (250, -.0629444792801),
    ),
    'slide10_push3': (
        (0, .00285656478667), (20, 4.49204341631), (30, 3.82726204023),
        (50, 1.51927330492), (60, .50425693609), (80, -.211998751453),
    ),
}


def configuration(config, push_force):
    level = config.get('level_coast') or {}
    raw = level.get('direct_pwm_replay')
    if raw is None:
        return None
    if not isinstance(raw, dict) or set(raw) - {'profile', 'torque_to_pwm_ratio', 'trim_nm'}:
        raise ValueError('level_coast.direct_pwm_replay contains invalid settings')
    if not isinstance(raw.get('profile'), str) or raw['profile'] not in _PROFILES:
        raise ValueError('direct_pwm_replay.profile must select slide10_push1, slide10_push2, or slide10_push3')
    gain, trim = raw.get('torque_to_pwm_ratio'), raw.get('trim_nm', 0.)
    if type(gain) not in (int, float) or not 0. < gain <= MAX_RATIO_PER_NM:
        raise ValueError('direct_pwm_replay.torque_to_pwm_ratio requires a calibrated value in (0, 22.22222]')
    if type(trim) not in (int, float) or not -MAX_TRIM_NM <= trim <= MAX_TRIM_NM:
        raise ValueError('direct_pwm_replay.trim_nm must be in [-0.015, 0.015]')
    wrench = config.get('wrench_interaction') or {}
    release = (wrench.get('firmware_auto_brake') or {}).get('impulse_stop') or {}
    mass = wrench.get('mass')
    if (config.get('behavior') != 'level_coast' or config.get('detection_method') != 'model'
            or wrench.get('force_estimator') != 'specific_force' or wrench.get('state_source') != 'onboard'
            or level.get('push_mass_emulation') is not True or level.get('command_mode') != 'orientation'
            or level.get('translation_horizontal_only', True) is not True
            or release.get('mass_kg') != VIRTUAL_MASS_KG or push_force is None
            or type(mass) not in (int, float) or not .05 <= mass < VIRTUAL_MASS_KG
            or mass != push_force['airframe_mass_kg']):
        raise ValueError('direct_pwm_replay requires horizontal 356 g level_coast mass emulation with KID specific force')
    return dict(profile=raw['profile'], torque_to_pwm_ratio=float(gain), trim_nm=float(trim),
                airframe_mass_kg=float(mass), max_force_n=min(
                    MAX_THRUST_N, push_force['max_force_n'],
                    mass * 9.81 * math.tan(math.radians(push_force['max_tilt_deg']))))


def prepare(cf, settings):
    """Configure the FC while grounded, with fresh readback before enabling."""
    capability = {'pushRender.pwmVersion': 1}
    enabled = 'pushRender.pwmEnabled'
    parameters = {'pushRender.pwmNmToRatio': settings['torque_to_pwm_ratio'],
                  'pushRender.pwmTrimNm': settings['trim_nm']}
    toc = getattr(getattr(cf.param, 'toc', None), 'toc', {}).get('pushRender', {})
    missing = [key for key in (*capability, enabled, *parameters) if key.split('.')[1] not in toc]
    if missing:
        raise RuntimeError('connected FC lacks direct PWM replay parameters: ' + ', '.join(missing))
    cf._direct_pwm_replay = None
    confirm_firmware_mode_parameters(cf.param, expected=capability)
    cf.param.set_value(enabled, '0')
    confirm_firmware_mode_parameters(cf.param, expected={enabled: 0})
    for name, value in parameters.items():
        cf.param.set_value(name, str(value))
    confirm_firmware_mode_parameters(cf.param, expected=parameters)
    cf.param.set_value(enabled, '1')
    confirm_firmware_mode_parameters(cf.param, expected={**capability, **parameters, enabled: 1})
    cf._direct_pwm_replay = DirectPwmReplay(settings)


def send(cf, direction, height, thrust_n, session, sequence):
    dx, dy = direction
    if (not math.isclose(math.hypot(dx, dy), 1., abs_tol=.01) or not math.isfinite(height)
            or not 0. <= thrust_n <= MAX_THRUST_N or not 1 <= session <= 65535
            or not 1 <= sequence <= 65535):
        raise ValueError('invalid direct PWM replay command')
    packet = CRTPPacket()
    packet.set_header(CRTPPort.COMMANDER_GENERIC, 0)
    packet.data = _COMMAND.pack(_COMMAND_TYPE, dx, dy, height, thrust_n, session, sequence)
    cf.send_packet(packet)


def _acceleration(profile, t_s):
    t_ms = 1000. * t_s
    if t_ms < 0 or t_ms >= profile[-1][0]:
        return 0.
    upper = bisect_right(profile, (t_ms, float('inf')))
    (left_t, left_f), (right_t, right_f) = profile[upper - 1:upper + 1]
    return max(0., left_f + (right_f - left_f) * (t_ms - left_t) / (right_t - left_t)) / SOURCE_MASS_KG


class DirectPwmReplay:
    """Send a bounded force target while the confirmed push and force input remain valid."""

    def __init__(self, settings):
        self.settings = dict(settings)
        self.profile = _PROFILES[settings['profile']]
        self.duration = self.profile[-1][0] / 1000.
        self.session = 0
        self.reset()

    def reset(self):
        self.started_at = None
        self.sequence = 0
        self.force_sample = None
        self.integral = 0.
        self.target = None
        self.status = 'idle'

    def update(self, *, now, sample_time, age_s, force_n, direction, yaw, valid):
        if self.status not in ('idle', 'active'):
            return
        if not (valid and sample_time is not None and math.isfinite(sample_time)
                and math.isfinite(age_s) and 0. <= age_s < MAX_FORCE_AGE_S
                and math.isfinite(force_n) and math.isfinite(yaw)):
            self.status = 'invalid_force'
            return
        if abs(math.cos(yaw) * direction[0] + math.sin(yaw) * direction[1]) > MAX_FORWARD_ALIGNMENT:
            self.status = 'push_axis_outside_roll_envelope'
            return
        if self.started_at is None:
            self.started_at = now
            self.session = self.session % 65535 + 1
            self.status = 'active'
        elapsed = now - self.started_at
        if elapsed >= self.duration:
            self.status = 'complete'
            return
        if self.force_sample is not None and sample_time <= self.force_sample[0]:
            return
        new_sample = (sample_time, now - age_s)
        dt = 0. if self.force_sample is None else sample_time - self.force_sample[0]
        if dt >= MAX_FORCE_AGE_S:
            self.status = 'force_sample_gap'
            return
        self.force_sample = new_sample
        acceleration = _acceleration(self.profile, elapsed)
        reference = VIRTUAL_MASS_KG * acceleration
        rising = max(0., (acceleration - _acceleration(self.profile, elapsed - .005)) / .005)
        demand = (VIRTUAL_MASS_KG - self.settings['airframe_mass_kg']) * (acceleration + .012 * rising)
        error = reference - force_n
        demand += .14 * error
        cap = self.settings['max_force_n']
        if (.1 <= elapsed < self.duration - .04
                and (demand + self.integral < cap if error > 0. else demand + self.integral > 0.)):
            self.integral = max(-.08, min(.08, self.integral + .75 * error * dt))
        self.target = (reference, force_n, max(0., min(cap, demand + self.integral)))

    def command(self, now):
        if self.status != 'active':
            return None
        if now - self.started_at >= self.duration:
            self.status = 'complete'
            return None
        if now - self.force_sample[1] >= MAX_FORCE_AGE_S:
            self.status = 'stale_force'
            return None
        self.sequence += 1
        return self.target[2], self.session, self.sequence

    def diagnostics(self):
        return dict(direct_pwm_replay_status=self.status,
                    direct_pwm_replay_session=self.session if self.started_at is not None else None,
                    direct_pwm_replay_reference_N=None if self.target is None else self.target[0],
                    direct_pwm_replay_measured_N=None if self.target is None else self.target[1],
                    direct_pwm_replay_opposition_N=None if self.target is None else self.target[2])
