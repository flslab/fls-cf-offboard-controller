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
    if not isinstance(settings, dict) or set(settings) - {'target_mass_g', 'imu_from_com_m'}:
        raise ValueError('Unknown FC KID configuration')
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


def log_block():
    # 4 flag bytes + 5 floats + uint16 = 26 bytes, one USB log packet.
    fields = {k: ('uint8_t', '1') for k in ('phase', 'reason', 'active', 'handValid')}
    fields.update(forceN=('float', 'N'), targetN=('float', 'N'), handV=('float', 'm/s'),
                  predV=('float', 'm/s'), torqueNm=('float', 'Nm'), clips=('uint16_t', 'count'))
    return {'log_period_ms': 2, **{'fcKid.'+k: {'type': t, 'unit': u, 'data': []}
                                   for k, (t, u) in fields.items()}}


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
    if firmware_tag(cf) != TAG:
        raise RuntimeError('Expected the active-capable LB12 firmware '+TAG)
    return confirm_firmware_mode_parameters(cf.param, expected={
        'cpu.id0': 1704004, 'cpu.id1': 825577738, 'cpu.id2': 892548407,
        'system.selftestPassed': 1, 'fcKid.version': 1, MODE: 0,
        'fcKid.gateN': .025, 'pushRender.pwmEnabled': 0, 'colAv.enable': 0})


def preflight(controller):
    check_launch(controller)
    verify_board(controller.cf)
    status = fresh(controller.log_manager, GROUP)
    if any(status['fcKid.'+key] != 0 for key in ('phase', 'reason', 'active')):
        raise RuntimeError('FC KID must start idle')
    LOG.info('LB12 FC KID verified: %s, %d g, CoM to IMU (m) %s', TAG, MASS_G, IMU_FROM_COM_M)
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
                raise RuntimeError('FC KID stopped, reason='+str(status['fcKid.reason']))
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
