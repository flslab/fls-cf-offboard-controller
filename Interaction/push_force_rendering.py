"""Opt-in FC push-force rendering for the level-coast contact phase."""

import math
import struct

from cflib.crtp.crtpstack import CRTPPacket, CRTPPort

from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters

_PACKET_TYPE = 12
_PARAMETERS = {
    'airframe_mass_kg': ('mass', .17, .05, .5),
    'constant_force_n': ('force', 0., 0., 1.),
    'stiffness_n_m': ('stiffness', 0., 0., 20.),
    'damping_n_s_m': ('damping', 0., 0., 5.),
    'inertia_kg': ('inertia', 0., 0., .5),
    'max_force_n': ('forceMax', .20, .01, 1.),
    'lateral_kp_s2': ('lateralKp', 8., 0., 30.),
    'lateral_kd_s': ('lateralKd', 4., 0., 15.),
    'max_tilt_deg': ('tiltMax', 8., 1., 20.),
}


def configuration(level_coast):
    raw = level_coast.get('push_force_rendering')
    if raw is None:
        return None
    if not isinstance(raw, dict) or set(raw) - _PARAMETERS.keys():
        raise ValueError('level_coast.push_force_rendering contains invalid settings')
    if level_coast.get('command_mode') != 'orientation':
        raise ValueError('push_force_rendering requires level_coast.command_mode: orientation')
    settings = {}
    for key, (_, default, lower, upper) in _PARAMETERS.items():
        value = raw.get(key, default)
        if (type(value) not in (int, float) or not math.isfinite(value)
                or not lower <= value <= upper):
            raise ValueError(f'push_force_rendering.{key} must be in [{lower}, {upper}]')
        settings[key] = float(value)
    if not any(settings[k] for k in ('constant_force_n', 'stiffness_n_m',
                                     'damping_n_s_m', 'inertia_kg')):
        raise ValueError('push_force_rendering requires a nonzero along-axis force term')
    return settings


def prepare(cf, settings):
    capabilities = {'pushRender.version': 1}
    if settings['max_tilt_deg'] > 15.:
        capabilities['pushRender.tiltCap'] = 20
    writable = {'pushRender.' + parameter: settings[key]
                for key, (parameter, _, _, _) in _PARAMETERS.items()}
    expected = {**capabilities, **writable, 'pushRender.enabled': 1}
    toc = getattr(getattr(cf.param, 'toc', None), 'toc', {}).get('pushRender', {})
    if missing := [name for name in expected if name.split('.')[1] not in toc]:
        raise RuntimeError('connected FC lacks push rendering parameters: ' + ', '.join(missing))
    confirm_firmware_mode_parameters(cf.param, expected=capabilities)
    cf._push_force_rendering = None
    cf.param.set_value('pushRender.enabled', '0')
    for name, value in writable.items():
        cf.param.set_value(name, str(value))
    cf.param.set_value('pushRender.enabled', '1')
    confirmed = confirm_firmware_mode_parameters(cf.param, expected=expected)
    cf._push_force_rendering = dict(settings)
    return confirmed


def send(cf, direction, height):
    packet = CRTPPacket()
    packet.set_header(CRTPPort.COMMANDER_GENERIC, 0)
    packet.data = struct.pack('<Bfff', _PACKET_TYPE, float(direction[0]),
                              float(direction[1]), float(height))
    cf.send_packet(packet)


def log_groups(mission):
    config = (mission or {}).get('Interaction', {}).get('config', {})
    if config.get('behavior') != 'level_coast':
        return {}
    level = config.get('level_coast') or {}
    settings = configuration(level)
    if level.get('direct_pwm_replay') is not None:
        from Interaction.direct_pwm_replay import configuration as pwm_configuration
        pwm_configuration(config, settings)
        fields = {'pwmActive': 'uint8_t', 'pwmLimited': 'uint8_t', 'pwmSession': 'uint16_t',
                  'pwmSequence': 'uint16_t', 'pwmOppN': 'float', 'pwmRollDeg': 'float',
                  'pwmTorqueNm': 'float', 'pwmDiff': 'float'}
        return {'PUSH_PWM': {'log_period_ms': 20, **{
            'pushRender.' + field: {'type': kind, 'data': []} for field, kind in fields.items()}}}
    if settings is None:
        return {}
    fields = {'active': 'uint8_t', 'resist': 'float', 'alongV': 'float', 'crossP': 'float',
              'roll': 'float', 'pitch': 'float'}
    return {'PUSH_RENDER': {'log_period_ms': 25, **{
        'pushRender.' + field: {'type': kind, 'data': []} for field, kind in fields.items()}}}
