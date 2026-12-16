"""LB12 only. Ordinary hover commands and a single opt-in to the FC observer/controller."""
import logging
import math
import struct
import time
from threading import Event

from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters

LOG = logging.getLogger(__name__)
NAME = 'fc_kid_active_lb12'
GROUP = 'FC_KID'
TAG = 'bolt-fckid-26121401'
DIAG_TAG = 'bolt-fckid-26121403'
CAP_TAG = 'bolt-fckid-26121404'
ROLL_TAG = 'bolt-fckid-26121405'
ADM_TAG = 'bolt-fcadm-26121406'
ACTIVE_BRAKE_TAG = 'bolt-fckid-26121407'
PRESET_YIELD_TAG = 'bolt-fcyld-26121502'
PRESET_YIELD_VERSION = 7
YIELD_TAG = 'bolt-fcyld-26121503'
YIELD_VERSION = 8
TRANSLATION_TAG = 'bolt-fcyld-26121508'
TRANSLATION_XY_40DEG_TAG = 'bolt-fcyld-26121507'
TRANSLATION_XY_ORIGINAL_TAG = 'bolt-fcyld-26121506'
ROLL_ONLY_TAG = 'bolt-fcyld-26121505'
TRANSLATION_PREVIOUS_TAG = 'bolt-fcyld-26121504'
ROLL_ONLY_VERSION = 9
TRANSLATION_VERSION = 10
YIELD_VERSIONS = {PRESET_YIELD_VERSION, YIELD_VERSION, ROLL_ONLY_VERSION, TRANSLATION_VERSION}
YIELD_CONTROLLER = 'yield_admittance'
PRESET_YIELD_MASSES = (340, 85)
MASS_PARAM = 'fcKid.massG'
YIELD_PARAM = 'fcKid.yieldAtN'
PUSH_PARAM = 'fcKid.push'
XY_PUSH_PARAM = 'fcKid.pushXY'
ADM_FIELDS = {'virtA', 'virtV', 'posErr', 'boundary'}
IMAGE_TAGS = {ROLL_ONLY_VERSION: ROLL_ONLY_TAG, TRANSLATION_VERSION: TRANSLATION_TAG, YIELD_VERSION: YIELD_TAG,
              PRESET_YIELD_VERSION: PRESET_YIELD_TAG,
              5: ADM_TAG, 1: TAG, 2: DIAG_TAG, 3: CAP_TAG, 4: ROLL_TAG}
MIX_GROUP = 'FC_KID_MIX'
MIX_FIELDS = dict(mixFault='uint8_t', mixMotor='uint8_t', faultUs='uint32_t',
                  pidRoll='int16_t', **{f'base{i}': 'int32_t' for i in range(1, 5)})
CAP_SETTINGS = {'fcKid.capN': 1.26, 'fcKid.maxV': 1.50, 'fcKid.maxRate': 30.0}
DIAG_GROUP = 'FC_KID_DIAG'
STOP_REASONS = {
    1: 'IMU sample', 2: 'IMU timing', 3: 'axis orientation', 4: 'control authority',
    5: 'motor mixer', 6: 'warmup noise', 7: 'timeout', 8: 'force residual > 0.85 N',
    9: 'CoM speed > 0.60 m/s', 10: 'angular speed > 8 rad/s', 11: 'roll torque limit',
    12: 'virtual mass missing, invalid or changed during control',
    13: 'KID yield threshold missing, invalid or changed during control'}
FOLLOW_REASONS = {1: 'predicted unloading', 2: 'low load', 3: '200 ms tracking limit'}
MODE = 'fcKid.mode'
BEHAVIOR = 'fc_kid_active'
# The calibrated arm is compiled into this FC image. The Pi only checks it.
IMU_FROM_COM_M = (0.00331, 0.00509, -0.02272)
MASS_G = 356


def _fc_float(value):
    """Round to the same binary32 representation as PARAM_FLOAT on the FC."""
    return struct.unpack('<f', struct.pack('<f', float(value)))[0]


def _yield_force(settings):
    value = settings.get('yield_threshold_n')
    if type(value) in (int, float):
        try:
            force = _fc_float(value)
            if math.isfinite(force) and force > 0:
                return force
        except (OverflowError, struct.error):
            pass
    raise ValueError('yield_threshold_n must be a positive finite number in newtons')


def _yield_mass(settings):
    mass = settings.get('target_mass_g')
    if type(mass) is not int or not 1 <= mass <= 65535:
        raise ValueError('LB12 yield_admittance requires target_mass_g in 1–65535 whole grams')
    return mass


def requested(mission):
    cfg = ((mission or {}).get('Interaction') or {}).get('config') or {}
    if (cfg.get('behavior') != BEHAVIOR and 'fc_kid' not in cfg
            and 'fc_kid_active' not in cfg and (mission or {}).get('name') != NAME):
        return False
    if (cfg.get('behavior') != BEHAVIOR or mission['Interaction'].get('action') != 'translation'
            or set(cfg) - {'behavior', 'fc_kid', 'sensing', 'record_potentiometer'}
            or cfg.get('sensing', False) is not False
            or cfg.get('record_potentiometer', False) is not False
            or set(mission.get('drones', {})) != {'lb12'}):
        raise ValueError('Use the standalone LB12 FC KID mission without Pi push rendering')
    settings = cfg.get('fc_kid', {})
    if not isinstance(settings, dict) or set(settings) - {
            'target_mass_g', 'imu_from_com_m', 'controller', 'yield_threshold_n'}:
        raise ValueError('Unknown FC KID configuration')
    if settings.get('controller', 'tracking') not in ('tracking', 'admittance', YIELD_CONTROLLER):
        raise ValueError('Unknown FC KID controller')
    if settings.get('controller') == YIELD_CONTROLLER:
        _yield_mass(settings)
        _yield_force(settings)
    elif 'yield_threshold_n' in settings:
        raise ValueError('yield_threshold_n requires yield_admittance')
    elif settings.get('target_mass_g', MASS_G) != MASS_G:
        raise ValueError('LB12 FC KID firmware requires a 356 g target')
    if settings.get('imu_from_com_m', list(IMU_FROM_COM_M)) != list(IMU_FROM_COM_M):
        raise ValueError('LB12 FC KID firmware always applies the calibrated IMU offset')
    flight = mission['drones']['lb12']
    target = flight.get('target')
    seconds = flight.get('delta_t')
    if (not isinstance(target, list) or len(target) != 4
            or not all(type(x) in (int, float) and math.isfinite(x) for x in target)
            or type(seconds) not in (int, float) or not 2 <= seconds <= 15
            or flight.get('iterations') != 1 or flight.get('waypoints')
            or set(flight) - {'target', 'iterations', 'delta_t', 'waypoints', 'params'}):
        raise ValueError('Expected one stationary LB12 target and a 2 to 15 second time window')
    return True


def log_block(admittance=False):
    # 4 flag bytes + 5 floats + uint16 = 26 bytes, one USB log packet.
    fields = {k: ('uint8_t', '1') for k in ('phase', 'reason', 'active', 'handValid')}
    fields.update(forceN=('float', 'N'), targetN=('float', 'N'), handV=('float', 'm/s'),
                  predV=('float', 'm/s'), torqueNm=('float', 'Nm'), clips=('uint16_t', 'count'))
    if admittance:
        for name in ('handValid', 'handV', 'predV', 'targetN'):
            del fields[name]
        fields.update(boundary=('uint8_t', '1'), virtV=('float', 'm/s'),
                      virtA=('float', 'm/s^2'), posErr=('float', 'm'))
    return {'log_period_ms': 2, **{'fcKid.'+k: {'type': t, 'unit': u, 'data': []}
                                   for k, (t, u) in fields.items()}}


def diagnostic_block():
    fields = {'comV': 'm/s', 'padV': 'm/s', 'residualN': 'N', 'rateSq': 'rad^2/s^2',
              'threshold': 'N', 'followWhy': '1', 'phase': '1', 'reason': '1'}
    return {'log_period_ms': 2, **{
        'fcKid.'+k: {'type': 'uint8_t' if unit == '1' else 'float', 'unit': unit, 'data': []}
        for k, unit in fields.items()}}


def log_blocks(cf):
    toc = cf.log.toc.toc.get('fcKid', {})
    gated = 'yieldN' in toc
    blocks = {GROUP: log_block(not gated and ADM_FIELDS <= toc.keys())}
    if 'comV' in toc:
        blocks[DIAG_GROUP] = diagnostic_block()
    if gated:
        # Keep the latch and delay in the same 26-byte fast packet.
        # A zero delay can mean the FC yielded on the detection sample.
        fast = blocks[GROUP]
        fast['fcKid.yieldN'] = fast.pop('fcKid.targetN')
        fast['fcKid.cmdV'] = fast.pop('fcKid.predV')
        diag = blocks[DIAG_GROUP] = diagnostic_block()
        diag['fcKid.handValid'] = fast.pop('fcKid.handValid')
        fast['fcKid.yielded'] = {'type': 'uint8_t', 'unit': '1', 'data': []}
        diag['fcKid.clips'] = fast.pop('fcKid.clips')
        fast['fcKid.yieldMs'] = {'type': 'uint16_t', 'unit': 'ms', 'data': []}
    if gated or (DIAG_GROUP in blocks and set(MIX_FIELDS).union({'prep', 'returns'}) <= toc.keys()):
        if not gated:
            for key in ('prep', 'returns'):
                blocks[DIAG_GROUP]['fcKid.'+key] = {'type': 'uint8_t', 'unit': '1', 'data': []}
        # Latched across mode=0 so the landing stream can capture the fault.
        blocks[MIX_GROUP] = {'log_period_ms': 50, **{
            'fcKid.'+k: {'type': t, 'unit': 'us' if k == 'faultUs' else 'count', 'data': []}
            for k, t in MIX_FIELDS.items()}}
    if gated:
        blocks[MIX_GROUP][MASS_PARAM] = {'type': 'uint16_t', 'unit': 'g', 'data': []}
        required = {k.split('.')[1] for block in blocks.values() for k in block if k.startswith('fcKid.')}
        if required - toc.keys() or {'brakeOn', 'virtV', 'predV'} & toc.keys():
            raise RuntimeError('Incomplete or mixed FC KID yield telemetry layout')
    if DIAG_GROUP in blocks and 'brakeOn' in toc:
        blocks[DIAG_GROUP]['fcKid.brakeOn'] = {'type': 'uint8_t', 'unit': '1', 'data': []}
    return blocks


def mission_logs(cf, selected):
    blocks = log_blocks(cf)
    result = {**selected, **blocks}
    if DIAG_GROUP in blocks:
        # Reserve USB throughput for both 500 Hz streams. Keep pose, velocity,
        # rates and motor logs unchanged. Never modify shared mission defaults.
        for name in ('POS_VEL_CTL', 'ATT_RATE_CTL'):
            if name in selected:
                result[name] = {**selected[name], 'log_period_ms': 50}
    return result


def firmware_tag(cf):
    from cflib.crtp.crtpstack import CRTPPacket, CRTPPort
    ready, responses = Event(), []

    def callback(packet):
        if packet.channel == 1 and packet.data and packet.data[0] == 1:
            responses.append(bytes(packet.data[1:]).rstrip(b'\0').decode('ascii', 'replace'))
            ready.set()

    cf.add_port_callback(CRTPPort.PLATFORM, callback)
    try:
        packet = CRTPPacket()
        packet.set_header(CRTPPort.PLATFORM, 1)
        packet.data = (1,)
        cf.send_packet(packet, expected_reply=(1,))
        if not ready.wait(3):
            raise RuntimeError('LB12 firmware version did not respond')
        return responses[0]
    finally:
        cf.remove_port_callback(CRTPPort.PLATFORM, callback)


def fresh(logs, group):
    stamp = logs.get_latest_group_log_time(group)
    if stamp is None or not 0 <= time.time() - stamp < .10:
        raise RuntimeError('Missing or stale LB12 telemetry: '+group)
    return logs.get_latest_group_log_data(group)


def check_transport(controller):
    a = controller.args
    if not (a.interaction and a.orchestrated and a.drone_id == 'lb12' and a.vicon
            and a.controller_type == 'pid' and controller.uri == 'usb://0'
            and not (a.ground_test or a.skip_arm or a.skip_takeoff or a.skip_landing
                     or a.droneless or getattr(a, 'crazysim', False))
            and len(controller.missions) == 1):
        raise ValueError('FC KID requires the single LB12 USB, Vicon and PID mission')


def check_launch(controller):
    check_transport(controller)
    if getattr(controller.args, 'sense', False) or not requested(controller.mission):
        raise ValueError('Use the standalone LB12 FC KID mission without force sensing')


def verify_board(cf):
    tag = firmware_tag(cf)
    if tag == ACTIVE_BRAKE_TAG:
        version = 4
    elif tag == TRANSLATION_PREVIOUS_TAG:
        version = ROLL_ONLY_VERSION
    elif tag in (TRANSLATION_XY_ORIGINAL_TAG, TRANSLATION_XY_40DEG_TAG):
        version = TRANSLATION_VERSION
    else:
        version = next((v for v, name in IMAGE_TAGS.items() if name == tag), None)
    blocks = log_blocks(cf)
    if (version is None or (version >= 2) != (DIAG_GROUP in blocks)
            or (version >= 4) != (MIX_GROUP in blocks)
            or (version == 5) != ('fcKid.virtV' in blocks[GROUP])
            or (version in YIELD_VERSIONS) != ('fcKid.yieldN' in blocks[GROUP])
            or (tag == ACTIVE_BRAKE_TAG) != ('fcKid.brakeOn' in blocks.get(DIAG_GROUP, {}))):
        raise RuntimeError('Unexpected LB12 firmware or telemetry layout: '+str(tag))
    board = confirm_firmware_mode_parameters(cf.param, expected={
        'cpu.id0': 1704004, 'cpu.id1': 825577738, 'cpu.id2': 892548407,
        'system.selftestPassed': 1, 'fcKid.version': version, MODE: 0,
        'fcKid.gateN': .025, 'pushRender.pwmEnabled': 0, 'colAv.enable': 0,
        **(CAP_SETTINGS if version >= 3 else {})})
    return {**board, 'image_tag': tag}


def preflight(controller):
    controller._fc_kid_preflight_passed = False
    check_launch(controller)
    board = verify_board(controller.cf)
    controller._fc_kid_version = board['fcKid.version']
    settings = controller.mission['Interaction']['config'].get('fc_kid', {})
    version = controller._fc_kid_version
    expected = (YIELD_CONTROLLER if version in YIELD_VERSIONS else
                'admittance' if version == 5 else 'tracking')
    if settings.get('controller', 'tracking') != expected:
        raise RuntimeError(f'FC KID controller mismatch: firmware requires {expected} YAML')
    controller._fc_kid_v2 = controller._fc_kid_version >= 2
    if controller._fc_kid_v2:
        fresh(controller.log_manager, DIAG_GROUP)
    if controller._fc_kid_version >= 4:
        fresh(controller.log_manager, MIX_GROUP)
    status = fresh(controller.log_manager, GROUP)
    if any(status['fcKid.'+key] != 0 for key in ('phase', 'reason', 'active')):
        raise RuntimeError('FC KID must start idle')
    mass = settings.get('target_mass_g', MASS_G)
    if version in YIELD_VERSIONS:
        if version == PRESET_YIELD_VERSION and mass not in PRESET_YIELD_MASSES:
            raise ValueError('This LB12 firmware requires target_mass_g of 340 or 85; update the FC firmware')
        controller._fc_kid_mass = mass
        controller._fc_kid_yield_n = configure_yield(controller.cf.param, mass, settings)
    LOG.info('LB12 FC KID verified: %s, %d g, CoM to IMU (m) %s',
             board.get('image_tag', IMAGE_TAGS[controller._fc_kid_version]), mass, IMU_FROM_COM_M)
    controller._fc_kid_preflight_passed = True


def configure_yield(param, mass, settings):
    """Write and read back the settings on a verified, idle LB12."""
    threshold = _yield_force(settings)
    param.set_value(MASS_PARAM, str(mass))
    param.set_value(YIELD_PARAM, str(settings['yield_threshold_n']))
    board_settings = confirm_firmware_mode_parameters(
        param, expected={MASS_PARAM: mass, YIELD_PARAM: threshold, MODE: 0})
    if _fc_float(board_settings[YIELD_PARAM]) != threshold:
        raise RuntimeError('FC KID yield threshold readback mismatch')
    LOG.info('FC KID yield threshold verified at %.6g N', threshold)
    return threshold


def settled(logs, xyz):
    pose = fresh(logs, 'POS_ACC')
    motion = fresh(logs, 'VEL_ORI')
    return (all(abs(pose['stateEstimate.'+axis]-goal) < .08
                for axis, goal in zip('xyz', xyz))
            and all(abs(motion['stateEstimate.v'+axis]) < .06 for axis in 'xyz')
            and all(abs(motion['stateEstimate.'+axis]) < 4. for axis in ('roll','pitch')))


def run_hold(controller, target, seconds):
    """Stream one fixed position at ~100 Hz, never a force, attitude or PWM."""
    check_launch(controller)
    if not getattr(controller, '_fc_kid_preflight_passed', False):
        raise RuntimeError('Missing FC KID preflight')
    controller._fc_kid_preflight_passed = False
    if not (len(target) == 4 and all(map(math.isfinite, target)) and 2.0 <= seconds <= 15.0):
        raise ValueError('Invalid LB12 hold')
    logs, param = controller.log_manager, controller.cf.param
    gated = controller._fc_kid_version in YIELD_VERSIONS
    if gated:
        settings = controller.mission['Interaction']['config']['fc_kid']
        if (settings.get('controller') != YIELD_CONTROLLER
                or settings.get('target_mass_g') != controller._fc_kid_mass
                or _yield_force(settings) != controller._fc_kid_yield_n):
            raise RuntimeError('FC KID mission changed after preflight')
    start = time.monotonic()
    stable_since = enabled_at = done_at = last = None
    previous = 0
    follow_logged = False
    yield_logged = False
    try:
        while True:
            controller._safe_sleep(0)
            now = time.monotonic()
            if last is not None and now-last >= .05:
                raise RuntimeError('LB12 position stream interrupted')
            last = now
            controller.ll_commander.send_position_setpoint(*target)
            status = fresh(logs, GROUP)
            phase = status['fcKid.phase']
            if gated and int(param.get_value(MASS_PARAM)) != controller._fc_kid_mass:
                raise RuntimeError('FC KID mass changed after preflight')
            if gated and _fc_float(param.get_value(YIELD_PARAM)) != controller._fc_kid_yield_n:
                raise RuntimeError('FC KID yield threshold changed after preflight')
            if phase != previous:
                LOG.info('FC KID phase=%s reason=%s', phase, status['fcKid.reason'])
                if phase == 1:
                    LOG.info('FC KID ready for one +Y push')
                previous = phase
            if phase not in (0, 1, 2, 3, 4) or status['fcKid.reason'] != 0:
                code = status['fcKid.reason']
                detail = STOP_REASONS.get(code, 'unknown')
                if controller._fc_kid_version >= 3:
                    detail = {8: 'unexpected reserved code', 9: 'CoM speed > 1.50 m/s',
                              10: 'angular speed > 30 rad/s'}.get(code, detail)
                if code == 3 and not controller._fc_kid_v2:
                    detail = 'v1 shared limit, specific cause unavailable'
                raise RuntimeError(f'FC KID stopped, reason={code} ({detail})')
            if phase == 2:
                follow_logged = False
            if gated and not yield_logged and status['fcKid.yielded']:
                LOG.info('FC KID yielded at %d ms after detection (%d g, %.6g N threshold)',
                         status['fcKid.yieldMs'], controller._fc_kid_mass, controller._fc_kid_yield_n)
                yield_logged = True
            if gated and phase == 4 and not yield_logged:
                LOG.info('FC KID completed without reaching %.6g N during tracking',
                         controller._fc_kid_yield_n)
                yield_logged = True
            if controller._fc_kid_v2 and phase == 3 and not follow_logged:
                diag = fresh(logs, DIAG_GROUP)
                why = diag['fcKid.followWhy']
                if why in FOLLOW_REASONS:
                    LOG.info('FC KID follow: %s, CoM speed %.3f m/s',
                             ('410 ms tracking limit' if gated and why == 3 else
                              'low load after prediction' if controller._fc_kid_version == 4
                              and why == 1 else FOLLOW_REASONS[why]), diag['fcKid.comV'])
                    follow_logged = True
            if enabled_at is None:
                if phase or status['fcKid.active']:
                    raise RuntimeError('Unexpected FC KID state before enable')
                if not settled(logs, target[:3]):
                    stable_since = None
                elif stable_since is None:
                    stable_since = now
                elif now-stable_since >= .5:
                    enabled_at = now
                    param.set_value(MODE, '2')
                if enabled_at is None and now-start >= 5.:
                    raise RuntimeError('No steady LB12 hover')
            elif phase == 0 and now-enabled_at > 2.1:
                raise RuntimeError('FC KID was not ready')
            elif phase and int(param.get_value(MODE)) != 2:
                raise RuntimeError('FC KID active mode not confirmed')
            elif phase == 4:
                if done_at is None:
                    done_at = now
                if now-done_at >= 1.:
                    break
            elif now-enabled_at >= seconds-1. and phase == 1:
                break
            if now-start > 5.+seconds+1.:
                raise RuntimeError('FC KID hold timed out')
            controller._safe_sleep(.010)
    finally:
        if enabled_at is not None:
            param.set_value(MODE, '0')
