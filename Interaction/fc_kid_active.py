"""LB12 only. Ordinary hover commands and a single opt-in to the FC observer/controller."""
import logging
import math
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
ADM_FIELDS = {'virtA', 'virtV', 'posErr', 'boundary'}
IMAGE_TAGS = {5: ADM_TAG, 1: TAG, 2: DIAG_TAG, 3: CAP_TAG, 4: ROLL_TAG}
MIX_GROUP = 'FC_KID_MIX'
MIX_FIELDS = dict(mixFault='uint8_t', mixMotor='uint8_t', faultUs='uint32_t',
                  pidRoll='int16_t', **{f'base{i}': 'int32_t' for i in range(1, 5)})
CAP_SETTINGS = {'fcKid.capN': 1.26, 'fcKid.maxV': 1.50, 'fcKid.maxRate': 30.0}
DIAG_GROUP = 'FC_KID_DIAG'
STOP_REASONS = {
    1: 'IMU sample', 2: 'IMU timing', 3: 'axis orientation', 4: 'control authority',
    5: 'motor mixer', 6: 'warmup noise', 7: 'timeout', 8: 'force residual > 0.85 N',
    9: 'CoM speed > 0.60 m/s', 10: 'angular speed > 8 rad/s', 11: 'roll torque limit'}
FOLLOW_REASONS = {1: 'predicted unloading', 2: 'low load', 3: '200 ms tracking limit'}
MODE = 'fcKid.mode'
BEHAVIOR = 'fc_kid_active'
# The calibrated arm is compiled into this FC image. The Pi only checks it.
IMU_FROM_COM_M = (0.00331, 0.00509, -0.02272)
MASS_G = 356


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
    if not isinstance(settings, dict) or set(settings) - {'target_mass_g', 'imu_from_com_m', 'controller'}:
        raise ValueError('Unknown FC KID configuration')
    if settings.get('controller', 'tracking') not in ('tracking', 'admittance'):
        raise ValueError('Unknown FC KID controller')
    if settings.get('target_mass_g', MASS_G) != MASS_G:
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
    blocks = {GROUP: log_block(ADM_FIELDS <= cf.log.toc.toc.get("fcKid", {}).keys())}
    if 'comV' in cf.log.toc.toc.get('fcKid', {}):
        blocks[DIAG_GROUP] = diagnostic_block()
    toc = cf.log.toc.toc.get('fcKid', {})
    if DIAG_GROUP in blocks and set(MIX_FIELDS).union({'prep', 'returns'}) <= toc.keys():
        for key in ('prep', 'returns'):
            blocks[DIAG_GROUP]['fcKid.'+key] = {'type': 'uint8_t', 'unit': '1', 'data': []}
        # Latched across mode=0 so the landing stream can capture the fault.
        blocks[MIX_GROUP] = {'log_period_ms': 50, **{
            'fcKid.'+k: {'type': t, 'unit': 'us' if k == 'faultUs' else 'count', 'data': []}
            for k, t in MIX_FIELDS.items()}}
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


def check_launch(controller):
    a = controller.args
    if not (a.interaction and a.orchestrated and a.drone_id == 'lb12' and a.vicon
            and a.controller_type == 'pid' and controller.uri == 'usb://0'
            and not (a.ground_test or a.skip_arm or a.skip_takeoff or a.skip_landing
                     or a.droneless or getattr(a, 'crazysim', False))
            and not getattr(a, 'sense', False)
            and len(controller.missions) == 1 and requested(controller.mission)):
        raise ValueError('FC KID requires the single LB12 USB, Vicon and PID mission')


def verify_board(cf):
    tag = firmware_tag(cf)
    version = next((v for v, name in IMAGE_TAGS.items() if name == tag), None)
    blocks = log_blocks(cf)
    if (version is None or (version >= 2) != (DIAG_GROUP in blocks)
            or (version >= 4) != (MIX_GROUP in blocks)
            or (version == 5) != ('fcKid.virtV' in blocks[GROUP])):
        raise RuntimeError('Unexpected LB12 firmware or telemetry layout: '+str(tag))
    return confirm_firmware_mode_parameters(cf.param, expected={
        'cpu.id0': 1704004, 'cpu.id1': 825577738, 'cpu.id2': 892548407,
        'system.selftestPassed': 1, 'fcKid.version': version, MODE: 0,
        'fcKid.gateN': .025, 'pushRender.pwmEnabled': 0, 'colAv.enable': 0,
        **(CAP_SETTINGS if version >= 3 else {})})


def preflight(controller):
    controller._fc_kid_preflight_passed = False
    check_launch(controller)
    board = verify_board(controller.cf)
    controller._fc_kid_version = board['fcKid.version']
    settings = controller.mission['Interaction']['config'].get('fc_kid', {})
    adm = settings.get('controller') == 'admittance'
    if adm != (controller._fc_kid_version == 5):
        raise RuntimeError('FC KID controller mismatch: admittance requires '+ADM_TAG+
                           ' and its dedicated YAML')
    controller._fc_kid_v2 = controller._fc_kid_version >= 2
    if controller._fc_kid_v2:
        fresh(controller.log_manager, DIAG_GROUP)
    if controller._fc_kid_version >= 4:
        fresh(controller.log_manager, MIX_GROUP)
    status = fresh(controller.log_manager, GROUP)
    if any(status['fcKid.'+key] != 0 for key in ('phase', 'reason', 'active')):
        raise RuntimeError('FC KID must start idle')
    LOG.info('LB12 FC KID verified: %s, %d g, CoM to IMU (m) %s',
             IMAGE_TAGS[controller._fc_kid_version], MASS_G, IMU_FROM_COM_M)
    controller._fc_kid_preflight_passed = True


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
    start = time.monotonic()
    stable_since = enabled_at = done_at = last = None
    previous = 0
    follow_logged = False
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
            if controller._fc_kid_v2 and phase == 3 and not follow_logged:
                diag = fresh(logs, DIAG_GROUP)
                why = diag['fcKid.followWhy']
                if why in FOLLOW_REASONS:
                    LOG.info('FC KID follow: %s, CoM speed %.3f m/s',
                             ('low load after prediction' if controller._fc_kid_version == 4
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
