from cflib import crazyflie
import argparse
from copy import deepcopy
import datetime
import gc
import json
from typing import Callable
import math
import random
import yaml
import logging
import numpy as np
import subprocess
import signal
from threading import Event
import time
from video_timing import clock_sample, epoch_clock_status
import traceback
import urllib.request
import urllib.error
import zmq

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils import uri_helper
from cflib.utils.reset_estimator import reset_estimator

from Interaction.interactions import (
    InteractionsControl,
    reset_pid_integrators_without_ack,
)
from Interaction.command_wrapper import CommandWrapper
from Interaction.commander_handoff import HandoffError, handoff_to_high_level
from Interaction.braking_repeat_test import validate_repeat_test_options
from Interaction.post_release_firmware_control_event import send_vicon_position_mirror
from Interaction.config import onboard_yaw_log_required
from Interaction.mission_profiles import resolve_mission_profiles
from Interaction.compressed_state_logs import (
    MAX_PAIR_SKEW_S,
    decode_kinematic_packet,
    validate_actuator_packet,
)

from smooth_controller import SmoothController
from tracker import (
    LocalizerState,
    MyGridRequest,
    Tracker,
    reset_estimator_and_acknowledge,
    wait_for_position_estimator,
)
from yaw_error import send_yaw_error
from logger import setup_logging
from pid_autotuner import PIDAutotuner
from viewpoint_transform import (
    affine_translation,
    transform_position,
    transform_yaw_rad,
    wrap_radians,
)

setup_logging()

logger = logging.getLogger(__name__)
IMU_VALIDATION_SWARM_API = 2
# Controller safety limits in m/s; mission YAML cannot override these.
MAX_VICON_TAKEOFF_SPEED = 0.6
VICON_INITIAL_TAKEOFF_HEIGHT = 1.0
VICON_INITIAL_TAKEOFF_SPEED = 0.6
MAX_TRACKER_TAKEOFF_SPEED = 0.25

pos_update_time_log = []
pos_update_profile_log = []


class LowBatteryException(Exception):
    pass


class EmergencyStopException(Exception):
    pass


class TrackingLostException(Exception):
    """The high-rate localizer lost position tracking during flight."""


def localizer_tracking_lost(controller):
    """True once the attached Tracker declared position tracking lost."""
    lost = getattr(getattr(controller, 'tracker', None), 'tracking_lost', None)
    return callable(getattr(lost, 'is_set', None)) and lost.is_set() is True


def create_trajectory_from_file(file_path, takeoff_altitude):
    waypoints = []
    with open(file_path, "r") as f:
        trajectory = json.load(f)

    fps = trajectory["fps"]
    start_position = trajectory["start_position"]
    segments = trajectory["segments"]

    #  go to start position
    x0, y0, z0 = 0, 0, takeoff_altitude
    x, y, z = start_position
    z = takeoff_altitude + z
    dx, dy, dz = x - x0, y - y0, z - z0

    # move to start point in 3 seconds
    N = 3 * fps
    for i in range(1, N + 1):
        waypoints.append([x0 + i * dx / N, y0 + i * dy / N, z0 + i * dz / N])

    # stay at start point for 1 second
    for i in range(fps):
        waypoints.append([x, y, z])

    for i in range(2):
        for segment in segments:
            positions = segment["position"]
            velocities = segment["velocity"]
            state = segment["state"]
            if state == "RETURN" and i == 2:
                break

            for p, v in zip(positions, velocities):
                x, y, z = p
                # vx, vy, vz = v
                # self.send_position_target(x, y, -self.takeoff_altitude-z)
                # self.send_position_velocity_target(x, y, -self.takeoff_altitude - z, vx, vy, -vz)
                waypoints.append([x, y, takeoff_altitude + z])

    #  go to start position
    last_p = waypoints[-1]
    for i in range(fps):
        waypoints.append([last_p[0] - i * last_p[0] / fps, last_p[1] - i * last_p[1] / fps,
                          last_p[2] - i * (last_p[2] - takeoff_altitude) / fps])

    return np.array(waypoints), fps


class Controller:
    # Optional build metadata, never an admission/arming condition.
    firmware_auto_brake_scurve_version = None

    def __init__(self, args):
        self.args = args
        if self._is_interaction_application():
            import Interaction.config as cfg
            self.cfg = cfg
        else:
            import config as cfg
            self.cfg = cfg
        if self.args.takeoff_altitude is None:
            self.args.takeoff_altitude = self.cfg.DEFAULT_HEIGHT
        if self.args.t is None:
            self.args.t = self.cfg.DEFAULT_DURATION
        if getattr(args, 'imu_validation_config', None):
            from Interaction.estimator_validation_flight import load_flight_config
            validation_config = load_flight_config(args.imu_validation_config)
            if validation_config.get('ram_trace'):
                raise ValueError('standard-controller IMU validation uses ordinary logs; RAM capture is not enabled')
            self.args.takeoff_altitude = validation_config['center_m'][2]
            self.args.init_pos = validation_config.get('initial_position_m',validation_config['center_m'])
            self.args.vicon_mode = validation_config.get('tracking_mode','rigidbody' if validation_config.get('rigidbody') else 'pointcloud')
            self.args.obj_name = validation_config.get('rigidbody')

        if self.args.radio:
            self.uri = uri_helper.uri_from_env(default=self.args.radio)
        else:
            self.uri = uri_helper.uri_from_env(default=self.cfg.DEFAULT_URI)
        self.scf = None
        self.cf = None
        self.hl_commander = None
        self.ll_commander = None
        self.manifest = None
        self.mission = None
        self.missions = []
        self.min_voltage = (
            0.0 if getattr(self.args, 'crazysim', False)
            else self.cfg.MIN_LIHV_VOLT * 2
        )

        self.mocap = None
        self.servo = None
        self.led = None
        self._led_update_callback = None
        self.tracker = None
        self.force_sensor = None
        self.rpi_power_monitor = None
        self.log_manager = None
        self.contact_attitude_shadow = None
        self._contact_attitude_shadow_prearm = None
        self.bat_logger = None
        self.sub_socket = None
        self.push_socket = None
        self.poller = None
        self.voltage = None
        self.deck_attached_event = Event()
        self.battery_critical = Event()
        self.low_voltage_sample_count = 0
        self.battery_critical_consecutive_samples = 2
        self.mission_start_time = 0
        self.mission_duration = 0
        self.animation_start_times = []
        self.animation_stop_times = []
        self.animation_clock_samples = []
        self.epoch_clock = epoch_clock_status()
        self.viewpoint_offsets = []
        self.reference_offsets = []
        self.smooth_controller = None
        self.blinker_process = None
        self.tracker_process = None
        self._marker_grid_mode = None

        self.flying = False
        self.failsafe = False
        self.init_coord = None
        self.mocap_frames = []
        self.use_flowdeck = self.args.check_deck is not None and self.args.check_deck == "bcFlow2"
        self.send_vicon_to_cf = True
        self.firmware_auto_brake_enabled = False
        self.firmware_auto_brake_response_time_s = None
        self.firmware_auto_brake_stop_distance_m = 0.0
        self.firmware_auto_brake_stop_deceleration_m_s2 = 3.6
        self._firmware_stop_deceleration_explicit = False
        self.firmware_auto_brake_stop_max_time_s = 6.0
        self.firmware_auto_brake_stop_min_peak = 0.3
        self.firmware_auto_brake_mode = 'two_phase'
        self._firmware_vicon_last_send_s = None
        self._firmware_vicon_mirror_error = None

        self._safe_sleep: Callable[[float], None]
        if self.args.orchestrated:
            self._safe_sleep = self._safe_sleep_orchestrated
        else:
            self._safe_sleep = self._safe_sleep_standalone

    def _is_interaction_application(self):
        return bool(
            getattr(self.args, 'interaction', False)
            or getattr(self.args, 'calibrate', False)
            or getattr(self.args, 'braking_test', False)
            or getattr(self.args, 'mpc', False)
            or getattr(self.args, 'baseline', False)
            or getattr(self.args, 'sense', False)
        )

    def __enter__(self):
        if (self.args.radio and not getattr(self.args, 'crazysim', False)
                and not getattr(self.args, 'imu_validation_session', None)):
            import cflib.crtp
            from cflib.utils.power_switch import PowerSwitch
            cflib.crtp.init_drivers(enable_serial_driver=True)
            try:
                PowerSwitch(self.uri).stm_power_cycle()
            except Exception as e:
                print(f"Failed to reboot {self.uri}: {e}")
            time.sleep(5)

        if self.args.droneless:
            logger.info("Testing Without Drone")
            self.cf = Crazyflie()
            return self

        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        try:
            self.stop()
        except Exception:
            if exc_type is None:
                raise
            # Cleanup must not replace the mission/link exception that caused
            # us to exit. stop() has already attempted every resource.
            logger.exception('Cleanup also failed; preserving original mission error.')

    def connect(self):
        logger.info(f"Connecting to {self.uri}...")
        cflib.crtp.init_drivers(enable_serial_driver=True)
        self.scf = SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache='./cache'))
        self.scf.open_link()
        self.cf = self.scf.cf
        logger.info(f"Connected")

    def disconnect(self):
        logger.info("Disconnecting...")
        planner = getattr(getattr(self, 'cf', None),
                          '_post_release_pi_planner', None)
        if planner is not None:
            try:
                planner.close()
            except Exception:
                logger.exception('Failed to close Pi event planner')
            finally:
                self.cf._post_release_pi_planner = None
        if self.scf:
            self.scf.close_link()
        logger.info("Disconnected.")

    def start(self):
        self.check_deck()
        self.load_manifest()
        self.configure_battery_threshold()
        self.setup_sockets()
        self.download_mission_config()
        self.prepare_mpc_mission()
        self.prepare_contact_attitude_experiment_mission()
        self.prepare_active_septic_brake_test()
        self.prepare_planar_only_braking_calibration()
        self.prepare_firmware_auto_brake()
        self.setup_logging()
        self.setup_contact_attitude_shadow()
        self.setup_force_sensor()
        self.setup_commander()
        if getattr(self.args, 'imu_validation_session', None):
            from Interaction.estimator_validation_controller import ControllerValidationCapture
            self._imu_validation_capture = ControllerValidationCapture(self)
        self.setup_motion_capture()
        self.setup_blinker()
        if not self.args.droneless:
            self.setup_smooth_controller()
            self.setup_led()
            self.setup_servo()
            self.setup_battery_watcher()
            if self._is_interaction_application():
                self.verify_onboard_wrench_logging()
            self.setup_tracker()
            if self.led:
                self.led.show_single_color(color=(230, 180, 0))
            self.save_init_coord()
            self.verify_contact_attitude_mocap_ready()
            self.setup_params()
            self.verify_firmware_auto_brake_ready()
            if self.led:
                self.led.show_single_color(color=(80, 240, 30))

        if getattr(self, '_imu_validation_capture', None) is not None:
            self._imu_validation_capture.prepare()
            if not self.args.orchestrated:
                input('Press ENTER to start standard controller takeoff, IMU sampling and landing (Ctrl+C to cancel): ')
        self.handshake()
        self.verify_contact_attitude_final_prearm_ready()
        self.mission_start_time = time.time()

        try:
            if not self.args.droneless:
                if self.led:
                    self.led.clear()
                if getattr(self, '_imu_validation_capture', None) is not None:
                    self._imu_validation_capture.arm_requested()
                waypoint = getattr(self, '_guarded_waypoint', None)
                if waypoint is not None:
                    safe_sleep = self._safe_sleep
                    waypoint.prepare(self.init_coord, self.args.takeoff_altitude,
                                     safe_sleep, self.args.mocap_ready_timeout)
                    self._safe_sleep = lambda seconds: waypoint.monitored_sleep(safe_sleep, seconds)
                try:
                    self.arm()
                    if waypoint is not None:
                        self._safe_sleep(0)
                except BaseException:
                    if waypoint is not None:
                        self.cf.platform.send_arming_request(False)
                    raise
                self.takeoff()
            self.run_mission()
        except BaseException as error:
            capture = getattr(self, '_imu_validation_capture', None)
            if capture is not None:
                capture.report['error'] = str(error) or type(error).__name__
                capture.save()
            raise

    def prepare_firmware_auto_brake(self):
        # Calibration produces the model; it cannot require that model or arm
        # the contact/release policy before its first calibration flight.
        if getattr(self.args, 'calibrate', False):
            self.firmware_auto_brake_enabled = False
            return
        translation = (self.mission or {}).get('Interaction', {}).get('config', {})
        if translation.get('behavior') == 'level_coast':
            from Interaction.level_coast import validate_level_coast
            validate_level_coast(translation, sensor_available=getattr(self.args, 'sense', False))
        wrench = ((self.mission or {}).get('Interaction', {})
                  .get('config', {}).get('wrench_interaction') or {})
        mode = wrench.get('firmware_auto_brake') or {}
        if not isinstance(mode, dict):
            raise ValueError('firmware_auto_brake must be a mapping')
        enabled = mode.get('enabled', False)
        if type(enabled) is not bool:
            raise ValueError('firmware_auto_brake.enabled must be boolean')
        self.firmware_auto_brake_enabled = enabled
        from Interaction.terminal_shadow import requested as terminal_shadow_requested
        terminal_shadow_requested(self.mission)
        from Interaction.impulse_stop import configuration as impulse_stop_configuration
        impulse_stop = impulse_stop_configuration(self.mission)
        from Interaction.firmware_pid_reset import reset_parameters
        self._firmware_reset_config = {key: mode[key] for key in (
            'reset_on_mode_change', 'reset_xy_on_scurve_transition') if key in mode}
        reset_parameters(self._firmware_reset_config)  # Validate before any writes.
        if not enabled:
            return
        brake_mode = mode.get('mode', 'two_phase')
        if brake_mode not in ('two_phase', 'zero_velocity', 'pi_joint', 'scurve'):
            raise ValueError('firmware_auto_brake.mode must be two_phase, '
                             'zero_velocity, pi_joint or scurve')
        self.firmware_auto_brake_mode = brake_mode
        command_mode = mode.get('command_mode', 'attitude')
        if command_mode not in ('attitude', 'velocity', 'position'):
            raise ValueError('firmware_auto_brake.command_mode must be attitude, velocity or position')
        if command_mode in ('velocity', 'position') and brake_mode != 'scurve':
            raise ValueError('velocity/position curve commands require mode: scurve')
        self.firmware_brake_command_mode = command_mode
        from Interaction.firmware_analytic_profile import profile_parameters
        self.firmware_analytic_profile = mode.get('analytic_profile')
        self._firmware_analytic_expected = profile_parameters(self.firmware_analytic_profile)
        if self._firmware_analytic_expected and (brake_mode != 'scurve' or
                self.firmware_analytic_profile['execution'] != command_mode):
            raise ValueError('analytic_profile requires scurve and execution matching command_mode')
        if command_mode == 'position' and not self._firmware_analytic_expected:
            raise ValueError('position curve execution requires analytic_profile')
        response = mode.get('response_model', {})
        if (not isinstance(response, dict)
                or type(response.get('enabled', False)) is not bool):
            raise ValueError('firmware_auto_brake.response_model needs boolean enabled')
        self.firmware_response_model_config = response
        compensated = bool(self._firmware_analytic_expected.get('hlCommander.pRelComp'))
        if compensated and not response.get('enabled', False):
            raise ValueError('response_compensation requires response_model.enabled: true')
        if self._firmware_analytic_expected and response.get('enabled', False) and not compensated:
            raise ValueError('analytic_profile model upload requires response_compensation')
        if response.get('enabled', False) and brake_mode != 'scurve':
            raise ValueError('calibrated response_model requires mode: scurve')
        if response.get('enabled', False) and command_mode == 'velocity':
            raise ValueError('velocity PID execution requires response_model.enabled: false; attitude fit is not a velocity-loop model')
        response_time = mode.get('response_time_s')
        if (isinstance(response_time, bool) or
                not isinstance(response_time, (int, float)) or
                not math.isfinite(response_time) or
                not 0.02 <= response_time <= 0.20):
            raise ValueError('firmware_auto_brake.response_time_s must be a '
                             'measured 0.02–0.20 s hardware response fit')
        self.firmware_auto_brake_response_time_s = float(response_time)
        # Optional S-curve target stop distance. Absent or 0 keeps the free
        # stop, whose distance is whatever the release state produces.
        stop = mode.get('stop_distance_m', 0.0)
        if (isinstance(stop, bool) or not isinstance(stop, (int, float)) or
                not math.isfinite(stop) or not 0.0 <= stop <= 10.0):
            raise ValueError('firmware_auto_brake.stop_distance_m must be '
                             '0 (free stop) or a distance up to 10 m')
        if stop and brake_mode != 'scurve':
            raise ValueError('firmware_auto_brake.stop_distance_m requires mode: scurve')
        self.firmware_auto_brake_stop_distance_m = float(stop)
        decel = mode.get('stop_deceleration_m_s2', 3.6)
        if (isinstance(decel, bool) or not isinstance(decel, (int, float)) or
                not math.isfinite(decel) or not 0 < decel <= 3.6):
            raise ValueError('firmware_auto_brake.stop_deceleration_m_s2 must be > 0 and <= 3.6 m/s^2')
        self.firmware_auto_brake_stop_deceleration_m_s2 = float(decel)
        self._firmware_stop_deceleration_explicit = 'stop_deceleration_m_s2' in mode
        profile = self.firmware_analytic_profile or {}
        distance_profile = (profile.get('shape') == 'velocity_scurve' and
            profile.get('execution') == 'attitude' and compensated and
            not profile.get('state_matched_start', False) and
            profile.get('position_tracking_bandwidth', 0) > 0 and
            profile.get('handoff') == 'curve_endpoint_forward')
        if stop > 0 and (response.get('enabled', False) or profile) and not distance_profile:
            raise ValueError('stop_distance_m requires compensated velocity_scurve attitude '
                'P/V/A/J tracking, curve_endpoint_forward and state_matched_start: false')
        if self._firmware_stop_deceleration_explicit and (brake_mode != 'scurve' or
                profile.get('shape') != 'velocity_scurve' or profile.get('state_matched_start', False)):
            raise ValueError('stop_deceleration_m_s2 requires velocity_scurve analytic_profile '
                'with state_matched_start: false')
        max_time = mode.get('stop_max_time_s', 6.0)
        if (isinstance(max_time, bool) or not isinstance(max_time, (int, float)) or
                not math.isfinite(max_time) or not 0.5 <= max_time <= 12.0):
            raise ValueError('firmware_auto_brake.stop_max_time_s must be 0.5–12 s')
        self.firmware_auto_brake_stop_max_time_s = float(max_time)
        min_peak = mode.get('stop_min_decel', 0.3)
        if (isinstance(min_peak, bool) or not isinstance(min_peak, (int, float)) or
                not math.isfinite(min_peak) or not 0.05 <= min_peak <= 3.9):
            raise ValueError('firmware_auto_brake.stop_min_decel must be 0.05–3.9 m/s^2')
        self.firmware_auto_brake_stop_min_peak = float(min_peak)
        level_scurve = (translation.get('behavior') == 'level_coast'
                        and (translation.get('level_coast') or {}).get('coast_command_mode') == 'scurve')
        from Interaction.realtime_jerking import configure_realtime_jerking
        self._firmware_realtime_jerking = configure_realtime_jerking(mode.get('realtime_jerking', False), decel)
        if self._firmware_realtime_jerking is not None and (
                not level_scurve or not (translation.get('level_coast') or {}).get('coasting_enabled', True)
                or brake_mode != 'scurve' or profile.get('shape') != 'velocity_scurve'
                or profile.get('state_matched_start') or profile.get('friction_from_interaction')
                or stop > 0 or impulse_stop is not None):
            raise ValueError('realtime_jerking requires a level_coast free-stop velocity_scurve '
                             'without state matching, friction or a distance request')
        if level_scurve and self.args.controller_type != 'pid':
            raise ValueError('S-curve coast requires the PID controller')
        full_pose_scurve = (brake_mode == 'scurve'
                            and self.args.vicon_mode == 'rigidbody')
        if not (self.args.interaction and (self.args.sense or level_scurve) and self.args.vicon
                and self.args.vicon_mode in ('rigidbody', 'pointcloud')
                and (not self.args.vicon_full_pose or full_pose_scurve) and self.args.log
                and not self.args.crazysim and not self.args.ground_test):
            raise ValueError('firmware auto brake requires hardware --interaction '
                             '--log, --sense (unless using level_coast scurve), and rigidbody or pointcloud '
                             'position-only Vicon (rigidbody full pose is also supported for scurve)')
        if (wrench.get('contact_attitude_shadow_enabled', False) or
                (wrench.get('post_release_estimator_control') or {}).get(
                    'enabled', False)):
            raise ValueError('firmware auto brake cannot share offboard EKF authority')

    def verify_firmware_auto_brake_ready(self):
        self.verify_firmware_pid_reset_ready()
        if not getattr(self, 'firmware_auto_brake_enabled', False):
            return
        curve_recorder = getattr(getattr(self, 'log_manager', None), 'curve_recorder', None)
        if curve_recorder is not None:
            curve_recorder.check()
            if curve_recorder.events_enabled:
                from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
                confirm_firmware_mode_parameters(self.cf.param, expected={
                    'hlCommander.curveVer':curve_recorder.protocol_version, 'hlCommander.curveLog':1})
        response_expected = getattr(self, '_firmware_response_expected', None)
        if response_expected is not None:
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            confirm_firmware_mode_parameters(self.cf.param, expected=response_expected)
            confirm_firmware_mode_parameters(self.cf.param, expected=self._firmware_response_pid)
        if self.firmware_auto_brake_mode == 'scurve':
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            expected_mode = {
                'hlCommander.pRelMode': 2,
                'hlCommander.pRelScD': self.firmware_auto_brake_stop_distance_m,
                'hlCommander.pRelScT': self.firmware_auto_brake_stop_max_time_s,
                'hlCommander.pRelScB': self.firmware_auto_brake_stop_min_peak,
                'kalmanPRel.scEnable': 1,
            }
            toc = getattr(getattr(self.cf.param, 'toc', None), 'toc', {})
            for name in ('pRelJoint', 'pRelHost'):
                if name in toc.get('hlCommander', {}):
                    expected_mode['hlCommander.' + name] = 0
            if (getattr(self, 'firmware_brake_command_mode', 'attitude') == 'velocity'
                    or getattr(self, '_firmware_analytic_expected', {})):
                expected_mode.update({'hlCommander.pRelVelCmd': 1, 'hlCommander.pRelAdapt': 0})
            expected_mode.update(getattr(self, '_firmware_curve_expected',
                                         getattr(self, '_firmware_analytic_expected', {})))
            if expected_mode.get('hlCommander.pRelHold') == 3:
                expected_mode['hlCommander.pRelEnd'] = 1
            confirmed = confirm_firmware_mode_parameters(self.cf.param, expected=expected_mode)
            logger.info('Experimental FC S-curve mode confirmed: %s', confirmed)
        if self.firmware_auto_brake_mode == 'pi_joint':
            planner = getattr(self.cf, '_post_release_pi_planner', None)
            if planner is None or not planner.status().get('ready', False):
                raise RuntimeError('Pi event planner is not prewarmed before arm')
            from Interaction.firmware_parameter_confirmation import (
                confirm_firmware_mode_parameters,
            )
            confirmed = confirm_firmware_mode_parameters(self.cf.param)
            if not planner.status().get('ready', False):
                raise RuntimeError('Pi event planner stopped during pre-arm '
                                   'parameter confirmation')
            logger.info('Pi event planner firmware mode confirmed: %s', confirmed)
            planner.sync_model()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            values = self.log_manager.get_latest_group_log_data('FIRMWARE_BRAKE')
            last_send = self._firmware_vicon_last_send_s
            if (values.get('hlCommander.pRelReady') == 1 and
                    values.get('hlCommander.pRelAutoSt') == 0 and
                    # Firmware pRelReady is already false when pRelAuto is off.
                    values.get('hlCommander.pRelEvtVer') == 1 and
                    values.get('hlCommander.pRelMode') == (
                        1 if self.firmware_auto_brake_mode == 'zero_velocity'
                        else 2 if self.firmware_auto_brake_mode == 'scurve' else 0) and
                    isinstance(values.get('hlCommander.pRelTau'), (int, float)) and
                    abs(values['hlCommander.pRelTau'] -
                        self.firmware_auto_brake_response_time_s) < 0.001 and
                    last_send is not None and
                    time.monotonic() - last_send < 0.05 and
                    self._firmware_vicon_mirror_error is None):
                logger.info('Firmware Vicon/15-state brake observer ready')
                return
            time.sleep(0.05)
        raise RuntimeError('firmware auto brake not ready before arm: '
                           f'mirror={self._firmware_vicon_mirror_error}, '
                           f'last_send={self._firmware_vicon_last_send_s}')

    def _setup_firmware_pid_reset_params(self):
        """Set and freshly confirm PID reset policy independently of braking."""
        if getattr(self.args, 'calibrate', False):
            self._firmware_reset_expected = {}
            return
        if getattr(self, 'flying', False):
            raise RuntimeError('PID reset policy must be configured while grounded')
        from Interaction.firmware_pid_reset import reset_parameters
        from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
        toc = getattr(getattr(self.cf.param, 'toc', None), 'toc', {})
        expected = reset_parameters(getattr(self, '_firmware_reset_config', {}), toc)
        missing = [key for key in expected
                   if key.split('.')[1] not in toc.get(key.split('.')[0], {})]
        if missing:
            raise RuntimeError('connected Bolt lacks PID reset parameters: ' + ', '.join(missing))
        self._firmware_reset_expected = expected
        if not expected:
            return
        for key, value in expected.items():
            self.cf.param.set_value(key, str(value))
        confirm_firmware_mode_parameters(self.cf.param, expected=expected)
        logger.info('Firmware PID reset policy confirmed: %s', expected)
        add_log = getattr(getattr(self, 'log_manager', None), 'add_log_entry', None)
        if callable(add_log):
            add_log('configs', {
                'time': time.time(), 'confirmed_parameters': dict(expected),
                'firmware_auto_brake_enabled': getattr(self, 'firmware_auto_brake_enabled', False),
            }, name='Firmware PID Reset Policy')

    def verify_firmware_pid_reset_ready(self):
        expected = getattr(self, '_firmware_reset_expected', {})
        if expected:
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            confirm_firmware_mode_parameters(self.cf.param, expected=expected)

    def _setup_firmware_auto_brake_params(self):
        """Opt-in event planner; never modify the shared position PID gains."""
        required = {
            'kalmanPRel': ('enable',),
            'hlCommander': ('pRelAuto', 'pRelMode', 'pRelTau'),
        }
        host_mode = self.firmware_auto_brake_mode == 'pi_joint'
        scurve_mode = self.firmware_auto_brake_mode == 'scurve'
        # pRelVelCmd is the legacy firmware selector for this bounded runtime;
        # pRelExec now selects its actual velocity/position/attitude execution.
        velocity_mode = scurve_mode and (getattr(self, 'firmware_brake_command_mode', 'attitude') == 'velocity'
                                        or bool(getattr(self, '_firmware_analytic_expected', {})))
        if host_mode:
            required['hlCommander'] += ('pRelJoint', 'pRelHost')
        if scurve_mode:
            required['hlCommander'] += ('pRelScD', 'pRelScT', 'pRelScB')
            required['kalmanPRel'] += ('scEnable',)
        if velocity_mode:
            required['hlCommander'] += ('pRelVelCmd', 'pRelAdapt')
        toc = getattr(getattr(self.cf.param, 'toc', None), 'toc', {})
        from Interaction.firmware_pid_reset import reset_parameters
        reset_expected = reset_parameters(getattr(self, '_firmware_reset_config', {}), toc)
        analytic = getattr(self, '_firmware_analytic_expected', {})
        curve_expected = dict(analytic)
        from Interaction.terminal_shadow import PARAMETER, requested as terminal_shadow_requested
        terminal_shadow = terminal_shadow_requested(self.mission)
        if terminal_shadow or PARAMETER.split('.')[1] in toc.get('hlCommander', {}):
            curve_expected[PARAMETER] = int(terminal_shadow)
        translation = (self.mission or {}).get('Interaction', {}).get('config', {})
        if (translation.get('behavior') == 'level_coast'
                and (translation.get('level_coast') or {}).get('coast_command_mode') == 'scurve'):
            # Explicitly clear a previous measured-speed gate on the same FC.
            curve_expected['hlCommander.pRelHoldG'] = 0
        capabilities = {'hlCommander.pRelEnd': 1} if analytic.get('hlCommander.pRelHold') == 3 else {}
        realtime_jerking = getattr(self, '_firmware_realtime_jerking', None)
        request_opt_in = (getattr(self, '_firmware_stop_deceleration_explicit', False) or
                          (bool(analytic) and self.firmware_auto_brake_stop_distance_m > 0))
        if realtime_jerking is not None:
            capabilities['hlCommander.pRelRTJVer'] = 1
            request_opt_in = True
        from Interaction.impulse_stop import configuration as impulse_stop_configuration
        impulse_stop = impulse_stop_configuration(self.mission)
        if impulse_stop is not None:
            capabilities['hlCommander.pRelImpVer'] = 1
            request_opt_in = True
        endpoint_control = (impulse_stop or {}).get('endpoint_tracking', False)
        if endpoint_control or 'pRelImpEnd' in toc.get('hlCommander', {}):
            curve_expected['hlCommander.pRelImpEnd'] = int(endpoint_control)
        if request_opt_in:
            capabilities['hlCommander.pRelReqVer'] = 1
        if request_opt_in or 'pRelScA' in toc.get('hlCommander', {}):
            curve_expected['hlCommander.pRelScA'] = (
                getattr(self, 'firmware_auto_brake_stop_deceleration_m_s2', 3.6) if velocity_mode else 3.6)
            if realtime_jerking is not None:
                curve_expected['hlCommander.pRelScA'] = realtime_jerking.max_deceleration_m_s2
        if request_opt_in:
            curve_expected.update({'hlCommander.pRelScD':self.firmware_auto_brake_stop_distance_m,
                'hlCommander.pRelScT':self.firmware_auto_brake_stop_max_time_s})
        if analytic.get('hlCommander.pRelFric'):
            capabilities['hlCommander.pRelMuVer'] = 1
        if 'pRelComp' in toc.get('hlCommander', {}):
            # A prior compensated mission must never leak into another mode.
            curve_expected.setdefault('hlCommander.pRelComp', 0)
        if 'pRelCompB' in toc.get('hlCommander', {}):
            curve_expected.setdefault('hlCommander.pRelCompB', 0)
        if 'pRelSeed' in toc.get('hlCommander', {}):
            curve_expected.setdefault('hlCommander.pRelSeed', 0)
        if 'pRelCompP' in toc.get('hlCommander', {}):
            # Omitted opt-in must clear an earlier experiment on the same FC.
            curve_expected.setdefault('hlCommander.pRelCompP', 0)
        if 'pRelFric' in toc.get('hlCommander', {}):
            curve_expected.setdefault('hlCommander.pRelFric', 0)
        if velocity_mode and not analytic:
            # New firmware separates reference shape from command execution.
            # pRelVelCmd alone can otherwise retain the default attitude path
            # (or a previous experiment's polynomial/bypass). Older velocity-
            # only firmware has no such selectors and keeps its original path.
            for name in ('pRelExec', 'pRelShape', 'pRelLite'):
                if name in toc.get('hlCommander', {}):
                    curve_expected['hlCommander.' + name] = 0
        for key in {**curve_expected, **capabilities, **reset_expected}:
            group, name = key.split('.', 1)
            required[group] = required.get(group, ()) + (name,)
        missing=[group+'.'+name for group,names in required.items()
                 for name in names if name not in toc.get(group,{})]
        if missing:
            raise RuntimeError('connected Bolt lacks firmware auto-brake parameters: '+', '.join(missing))
        if velocity_mode and not analytic and self.firmware_auto_brake_stop_distance_m > 0:
            raise ValueError('velocity curve requires free-stop distance 0')
        self._firmware_curve_expected = curve_expected
        if velocity_mode or reset_expected:
            self.cf.param.set_value('hlCommander.pRelAuto', '0')
        if capabilities:
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            confirm_firmware_mode_parameters(self.cf.param, expected=capabilities)
        self._setup_firmware_pid_reset_params()
        self.firmware_build_info = {}
        for name in ('pRelSVer', 'pRelAdVer', 'pRelJVer'):
            if name in toc.get('hlCommander', {}):
                try:
                    self.firmware_build_info['hlCommander.'+name] = int(
                        self.cf.param.get_value('hlCommander.'+name))
                except (KeyError, TypeError, ValueError, RuntimeError):
                    logger.warning('Firmware build metadata unavailable: %s', name)
        self.firmware_auto_brake_scurve_version = self.firmware_build_info.get('hlCommander.pRelSVer')
        logger.info('Firmware build metadata (diagnostic only): %s', self.firmware_build_info)
        response = getattr(self, 'firmware_response_model_config', {})
        if response.get('enabled', False):
            from Interaction.firmware_response_model import (
                DEFAULT_PATH, confirm_pid_context, load_model, upload_model,
            )
            from pathlib import Path
            configured = self.cfg.PID_VALUES_FLOWDECK if self.use_flowdeck else self.cfg.PID_VALUES
            current_pid = confirm_pid_context(self.cf.param, configured)
            path = Path(response.get('calibration_file', DEFAULT_PATH))
            if not path.is_absolute():
                path = Path(__file__).resolve().parent / path
            model = load_model(self.args.drone_id, path=path, pid_values=current_pid)
            if 'pRelAdapt' not in toc.get('hlCommander', {}):
                raise RuntimeError('firmware lacks calibrated response runtime')
            # Disable authority before the parameter transaction. Never enable
            # from cached values or leave an old model armed after failure.
            self.cf.param.set_value('hlCommander.pRelAuto', '0')
            self.cf.param.set_value('hlCommander.pRelAdapt', '0')
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            runtime_identity = {'pRelResp.runtime': 1}
            confirm_firmware_mode_parameters(self.cf.param, expected=runtime_identity)
            expected = upload_model(self.cf.param, model)
            expected.update(runtime_identity)
            # Upload/commit is independent of enabling the heavy replan worker.
            adaptive = 0 if analytic else 1
            self.cf.param.set_value('hlCommander.pRelAdapt', str(adaptive))
            expected['hlCommander.pRelAdapt'] = adaptive
            self._firmware_response_expected = expected
            self._firmware_response_pid = current_pid
            curve_recorder = getattr(getattr(self, 'log_manager', None), 'curve_recorder', None)
            if curve_recorder is not None:
                curve_recorder.events.write(dict(type='runtime_configuration',
                    **curve_recorder.ids,firmware=self.firmware_build_info,uploaded=expected,
                    calibration=model,pid_values=current_pid))
            logger.info('Calibrated response uploaded: source=%s id=%s file=%s',
                        model['source_log'], expected['pRelResp.id'], path)
        elif 'pRelAdapt' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelAdapt', '0')
            if 'commit' in toc.get('pRelResp', {}):
                self.cf.param.set_value('pRelResp.commit', '0')
            self._firmware_response_expected = None
        if 'pRelVelCmd' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelVelCmd', '1' if velocity_mode else '0')
        if not velocity_mode and 'pRelComp' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelComp', '0')
        if not velocity_mode and 'pRelCompB' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelCompB', '0')
        if not velocity_mode and 'pRelSeed' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelSeed', '0')
        if not velocity_mode and 'pRelCompP' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelCompP', '0')
        if not velocity_mode and 'pRelFric' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelFric', '0')
        if not velocity_mode and 'pRelScA' in toc.get('hlCommander', {}):
            self.cf.param.set_value('hlCommander.pRelScA', '3.6')
        if velocity_mode:
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            for key, value in curve_expected.items():
                self.cf.param.set_value(key, str(value))
            confirmed_curve = confirm_firmware_mode_parameters(self.cf.param, expected={
                'hlCommander.pRelVelCmd': 1, 'hlCommander.pRelAdapt': 0, **curve_expected, **capabilities})
            execution = {0: 'velocity', 1: 'position', 2: 'attitude'}[
                curve_expected.get('hlCommander.pRelExec', 0)]
            logger.info('Bounded firmware curve selected: execution=%s, profile=%s, '
                        'confirmed=%s; no adaptive worker', execution,
                        getattr(self, 'firmware_analytic_profile', None) or 'velocity_scurve',
                        confirmed_curve)
            recorder = getattr(getattr(self, 'log_manager', None), 'curve_recorder', None)
            if recorder is not None:
                recorder.events.write(dict(type='runtime_configuration', **recorder.ids,
                    firmware=self.firmware_build_info,
                    command_mode=execution,
                    analytic_profile=getattr(self, 'firmware_analytic_profile', None), confirmed_parameters=confirmed_curve,
                    pid_reset_parameters=reset_expected,
                    velocity_source={1: 'ordinary_firmware_state', 2: 'unified_vicon15'}.get(
                        analytic.get('kalmanPRel.feedback'), 'firmware_configured'),
                    response_model_used=bool(analytic.get('hlCommander.pRelComp')),
                    replanning=False,
                    requested_stop_distance_m=self.firmware_auto_brake_stop_distance_m,
                    nominal_deceleration_m_s2=getattr(self, 'firmware_auto_brake_stop_deceleration_m_s2', 3.6),
                    velocity_tail_s=analytic.get('hlCommander.pRelTail')))
        # Preparation happens before arming, never on the release critical path.
        # If startup fails, do not enable the firmware host-planning mode.
        planner = getattr(self.cf, '_post_release_pi_planner', None)
        if planner is not None:
            planner.close()
            self.cf._post_release_pi_planner = None
        if host_mode:
            from Interaction.post_release_pi_planner import PiEventPlanner
            planner = PiEventPlanner(self.cf)
            try:
                planner.start()
            except Exception:
                planner.close()
                raise
            self.cf._post_release_pi_planner = planner
            logger.info('Pi event planner prewarmed: %s', planner.status())
        # Continuously warm the Vicon KF / 15-state observer. An accepted
        # release selects it in firmware without restarting its Kalman task.
        self.cf.param.set_value('kalmanPRel.enable', '1')
        self.cf.param.set_value('hlCommander.pRelTau',
                                str(self.firmware_auto_brake_response_time_s))
        self.cf.param.set_value('hlCommander.pRelMode',
                                '1' if self.firmware_auto_brake_mode ==
                                'zero_velocity' else '2' if scurve_mode else '0')
        if scurve_mode:
            # Latched by firmware when the release plan is built; a later write
            # does not replan an accepted event.
            self.cf.param.set_value('hlCommander.pRelScD',
                                    str(self.firmware_auto_brake_stop_distance_m))
            self.cf.param.set_value('hlCommander.pRelScT',
                                    str(self.firmware_auto_brake_stop_max_time_s))
            self.cf.param.set_value('hlCommander.pRelScB',
                                    str(self.firmware_auto_brake_stop_min_peak))
        if 'scEnable' in toc.get('kalmanPRel', {}):
            self.cf.param.set_value('kalmanPRel.scEnable', '1' if scurve_mode else '0')
        # Clear any compiled-in host-planner switches in firmware-managed modes.
        for name in ('pRelJoint', 'pRelHost'):
            if name in toc.get('hlCommander', {}):
                self.cf.param.set_value('hlCommander.' + name,
                                        '1' if host_mode else '0')
        self.cf.param.set_value('hlCommander.pRelAuto', '1')

    def prepare_active_septic_brake_test(self):
        """Reject an uncalibrated active profile before arming the vehicle."""
        if not getattr(self.args, 'active_septic_brake_test', False):
            return
        from Interaction.active_septic_brake_test import (
            validate_active_septic_brake_test,
        )
        evidence = validate_active_septic_brake_test(
            self.mission,
            drone_id=self.args.drone_id,
            sense_axis=self.args.sense_axis,
            sense_sign=self.args.sense_sign,
        )
        logger.info('Active septic brake test pre-arm gate passed: %s', evidence)

    def prepare_planar_only_braking_calibration(self):
        """Fail before arming if the skipped XYZ stage has no saved result."""
        if not getattr(self.args, 'planar_braking_calibration', False):
            return
        from Interaction.wrench_model_calibration import (
            DEFAULT_CALIBRATION_PATH, load_required_xyz_calibration,
        )
        config = self.mission.get('Interaction', {}).get('config', {})
        wrench = config.get('wrench_interaction', {})
        if (self.mission.get('Interaction', {}).get('action') != 'translation'
                or wrench.get('state_source') != 'onboard'
                or not isinstance(wrench.get('planar_braking_calibration'), dict)):
            raise ValueError(
                'planar-only braking calibration requires the onboard '
                'translation mission with a configured planar sweep'
            )
        from Interaction.calibration_trial_readiness import (
            CalibrationTrialReadinessGate,
        )
        from Interaction.interactions import resolve_wrench_nominal_target
        from Interaction.planar_calibration_recovery import (
            BoundedPlanarCalibrationRecovery,
        )
        from Interaction.braking_response_calibration import (
            PlanarBrakingCalibration, braking_config_for_mode,
        )
        braking = braking_config_for_mode(
            wrench['planar_braking_calibration'], planar_only=True,
        )
        # The launch's private calibration mission enables this plan later;
        # validate the timing here before any flight command is possible.
        plan = PlanarBrakingCalibration(braking, start_after_s=0.0)
        minimum_trials = int(braking.get('minimum_trials_per_direction', 2))
        if plan.repetitions < minimum_trials:
            raise ValueError(
                'planar-only pulse count is below the unchanged minimum '
                'trials per direction required by the fit'
            )
        readiness = CalibrationTrialReadinessGate(braking)
        if readiness.trial_start_dwell_s < 2.0:
            raise ValueError(
                'planar-only braking calibration requires at least 2 s of '
                'stable position/speed/tilt before each pulse'
            )
        target = resolve_wrench_nominal_target(
            self.mission['drones'][self.args.drone_id]['target'],
            wrench, calibration_mode=True,
        )
        BoundedPlanarCalibrationRecovery(target[:3], braking)
        path = config.get('wrench_calibration_file', DEFAULT_CALIBRATION_PATH)
        entry = load_required_xyz_calibration(self.args.drone_id, path)
        logger.info(
            'Planar-only calibration reusing saved XYZ fit (%s samples) from %s',
            entry['fit']['sample_count'], path,
        )

    def prepare_mpc_mission(self):
        """Validate and freeze the private LMPC bootstrap mission pre-arm."""
        if not getattr(self.args, 'mpc', False):
            return
        from Interaction.mpc_bootstrap_calibration import (
            prepare_mpc_bootstrap_mission,
        )
        self.mission = prepare_mpc_bootstrap_mission(
            self.mission,
            drone_id=self.args.drone_id,
            controller_rate_hz=self.args.smooth_controller_rate,
        )
        if self.missions:
            self.missions[0] = self.mission

    def prepare_contact_attitude_experiment_mission(self):
        """Validate and freeze one of the three comparison flights pre-arm."""
        run = getattr(self.args, 'contact_attitude_run', None)
        try:
            wrench = self.mission['Interaction']['config'].get(
                'wrench_interaction'
            ) or {}
            embedded_run = wrench.get('contact_attitude_experiment_run')
        except (AttributeError, KeyError, TypeError):
            wrench = {}
            embedded_run = None
        if embedded_run is not None:
            from Interaction.contact_attitude_experiment import (
                experiment_run_config,
            )
            experiment_run_config(embedded_run)
            if run is None:
                raise ValueError(
                    'mission contact_attitude_experiment_run requires a '
                    'matching --contact-attitude-run selection'
                )
            if int(embedded_run) != int(run):
                raise ValueError(
                    'mission contact_attitude_experiment_run does not match '
                    '--contact-attitude-run'
                )
        post_release_control = wrench.get(
            'post_release_estimator_control'
        ) or {}
        if not isinstance(post_release_control, dict):
            raise ValueError(
                'post_release_estimator_control must be a mapping'
            )
        if (
            run is not None
            and post_release_control.get('enabled', False) is True
        ):
            raise ValueError(
                'contact-attitude comparison flights are shadow-only and '
                'cannot enable post-release estimator control'
            )
        if run is None:
            self.contact_attitude_diagnostics_enabled = (
                wrench.get('contact_attitude_shadow_enabled', False) is True
            )
            return
        from Interaction.contact_attitude_experiment import (
            prepare_contact_attitude_experiment_mission,
            validate_contact_attitude_cli,
        )
        validate_contact_attitude_cli(self.args)
        self.mission = prepare_contact_attitude_experiment_mission(
            self.mission, run
        )
        self.mission['Interaction']['config']['wrench_interaction'][
            'contact_attitude_shadow_post_release_vicon_position_fusion'
        ] = not bool(getattr(
            self.args, 'contact_attitude_shadow_no_vicon_position', False
        ))
        if self.missions:
            self.missions[0] = self.mission
        self.contact_attitude_diagnostics_enabled = True

    def setup_contact_attitude_shadow(self):
        """Construct and register the explicit shadow data path pre-arm.

        Callbacks stay inactive until the interaction starts, so they prove
        that every required CRTP stream is actually reaching the registered
        listener without filling the bounded shadow queue during takeoff.
        """
        previous = getattr(self, '_contact_attitude_shadow_prearm', None)
        if previous is not None:
            previous.close()
            if (
                self.log_manager is not None
                and getattr(
                    self.log_manager,
                    'contact_attitude_shadow_prearm',
                    None,
                ) is previous
            ):
                self.log_manager.contact_attitude_shadow_prearm = None
        self.contact_attitude_shadow = None
        self._contact_attitude_shadow_prearm = None
        run = getattr(self.args, 'contact_attitude_run', None)
        if run is None:
            return
        if self.log_manager is None:
            raise RuntimeError(
                'contact-attitude experiment requires flight logging'
            )
        from Interaction.contact_attitude_prearm import (
            ContactAttitudePrearmHandle,
        )
        from Interaction.contact_attitude_experiment import (
            CONTACT_ATTITUDE_PROTOCOL_VERSION,
            experiment_run_config,
        )
        from Interaction.contact_attitude_shadow import (
            shadow_evidence_config_kwargs,
        )

        wrench = self.mission['Interaction']['config']['wrench_interaction']
        release_behavior = (
            self.mission['Interaction']['config'].get('virtual_object', {})
            .get('release_behavior', {})
        )
        target = self.mission['drones'][self.args.drone_id]['target']
        nominal_yaw_deg = (
            target[3]
            if len(target) > 3
            else wrench.get('nominal_yaw_deg', 0.0)
        )
        shadow_evidence_kwargs = shadow_evidence_config_kwargs(
            wrench.get('post_release_estimator_control') or {}
        )
        handle = None
        try:
            handle = ContactAttitudePrearmHandle.build(
                log_manager=self.log_manager,
                mode=wrench['contact_attitude_shadow_mode'],
                experiment_run=wrench['contact_attitude_experiment_run'],
                vicon_orientation_forwarded=wrench[
                    'contact_attitude_vicon_orientation_forwarded'
                ],
                fuse_vicon_position_after_release=wrench.get(
                    'contact_attitude_shadow_post_release_vicon_position_fusion',
                    True,
                ),
                alignment_yaw_deg=float(nominal_yaw_deg),
                release_confirmation_dwell_s=float(
                    release_behavior.get('unloaded_dwell_s', 0.05)
                ),
                shadow_evidence_kwargs=shadow_evidence_kwargs,
            )
            self.contact_attitude_shadow = handle.shadow
            self._contact_attitude_shadow_prearm = handle
            # The interaction object receives the same logger, so this handle
            # is the single owner transferred from pre-arm to runtime.
            self.log_manager.contact_attitude_shadow_prearm = handle
            self.log_manager.add_log_entry('events', {
                'time': time.time(),
                'name': 'Contact Attitude Shadow Prepared Pre-Arm',
                'protocol_version': CONTACT_ATTITUDE_PROTOCOL_VERSION,
                'experiment_run': int(run),
                'shadow_mode': wrench['contact_attitude_shadow_mode'],
                'vicon_mode': experiment_run_config(int(run))['vicon_mode'],
                'vicon_orientation_forwarded_to_onboard_ekf': wrench[
                    'contact_attitude_vicon_orientation_forwarded'
                ],
                'shadow_post_release_vicon_position_fusion': wrench.get(
                    'contact_attitude_shadow_post_release_vicon_position_fusion',
                    True,
                ),
                'alignment_nominal_yaw_deg': float(nominal_yaw_deg),
                'shadow_only': True,
                'command_authority': False,
                'listeners_registered_pre_arm': True,
                'listener_queueing_active': False,
            })
        except Exception:
            if handle is not None:
                handle.close()
            self.contact_attitude_shadow = None
            self._contact_attitude_shadow_prearm = None
            if self.log_manager is not None:
                self.log_manager.contact_attitude_shadow_prearm = None
            raise

    def verify_contact_attitude_mocap_ready(self):
        """Fail pre-arm unless one routed Vicon frame matches the run contract."""
        run = getattr(self.args, 'contact_attitude_run', None)
        if run is None:
            return
        if self.contact_attitude_shadow is None:
            raise RuntimeError('contact-attitude shadow was not prepared pre-arm')
        handle = self._contact_attitude_shadow_prearm
        if handle is None or not handle.verified:
            raise RuntimeError(
                'contact-attitude listeners were not verified pre-arm'
            )
        handle.assert_fresh(
            now_s=time.monotonic(),
            max_age_s=self.contact_attitude_shadow.config.max_packet_host_age_s,
        )
        try:
            frame = self._get_latest_mocap_frame()
        except (IndexError, KeyError, TypeError) as error:
            raise RuntimeError(
                'contact-attitude experiment has no Vicon frame pre-arm'
            ) from error
        position = np.asarray(frame.get('tvec'), dtype=float)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            raise RuntimeError(
                'contact-attitude experiment Vicon position is invalid pre-arm'
            )
        expected_orientation_route = run == 3
        if (
            frame.get('position_forwarded_to_onboard_ekf') is not True
            or frame.get('orientation_forwarded_to_onboard_ekf')
            is not expected_orientation_route
        ):
            raise RuntimeError(
                'contact-attitude experiment Vicon route is invalid pre-arm'
            )
        if run in (2, 3):
            quaternion = np.asarray(frame.get('quat'), dtype=float)
            if (
                quaternion.shape != (4,)
                or not np.all(np.isfinite(quaternion))
                or float(np.linalg.norm(quaternion)) <= 1e-12
            ):
                raise RuntimeError(
                    'contact-attitude rigid-body quaternion is invalid pre-arm'
                )

    def verify_contact_attitude_final_prearm_ready(self):
        """Recheck exact listener freshness after handshake and before arm."""
        if getattr(self.args, 'contact_attitude_run', None) is None:
            return
        self.verify_contact_attitude_mocap_ready()

    def stop(self):
        if getattr(self, '_stop_started', False):
            return
        self._stop_started = True
        self.mission_duration = time.time() - self.mission_start_time
        cleanup_errors = []

        def attempt(name, action):
            try:
                action()
            except Exception as error:
                cleanup_errors.append(error)
                logger.exception('%s failed; continuing resource cleanup.', name)

        if self.servo:
            attempt('Servo safe position', self._set_safe_servo_angles)
            if self.args.ground_test:
                time.sleep(1)

        hover_xy = getattr(self, '_estimator_hover_xy', None)
        if hover_xy is not None:
            attempt('Stop estimator XY sampling/loading', hover_xy.close)
        selector = getattr(getattr(self, 'cf', None), '_level_coast_estimator_selector', None)
        if selector is not None and selector.prepared:
            attempt('Restore default S-curve estimator', selector.close)

        attempt('Landing (not confirmed on error)', self.land)
        if getattr(self, '_imu_validation_capture', None) is not None:
            attempt('IMU validation capture finish', lambda: self._imu_validation_capture.finish(
                not self.flying and not cleanup_errors))
        if getattr(getattr(self, 'cf', None), '_interaction_ram_recorder', None) is not None:
            from Interaction.estimator_ram_trace import finish_interaction_recorder
            attempt('Frozen RAM trace download after landing', lambda: finish_interaction_recorder(self))

        yaw_damping = getattr(self, '_offboard_yaw_damping', None)
        if yaw_damping is not None:
            if getattr(self, 'flying', True):
                cleanup_errors.append(RuntimeError(
                    'Yaw gains not restored while still flying; recovery backup retained'))
            else:
                attempt('Yaw-angle PID restore', yaw_damping.restore)

        position_pid = getattr(self, '_offboard_position_pid', None)
        if position_pid is not None:
            if getattr(self, 'flying', True):
                cleanup_errors.append(RuntimeError(
                    'XY PID gains not restored while still flying; recovery backup retained'))
            else:
                attempt('Position-follow XY PID restore', position_pid.restore)

        if self.bat_logger:
            attempt('Battery logger stop', self.bat_logger.stop)

        if self.mocap:
            attempt('Mocap stop', self.mocap.stop)

        handle = getattr(self, '_contact_attitude_shadow_prearm', None)
        if handle is not None:
            try:
                handle.close()
            except Exception:
                logger.exception(
                    'Failed to close contact-attitude pre-arm listeners'
                )

        if self.force_sensor:
            attempt('Force sensor stop', self.force_sensor.stop)

        if self.rpi_power_monitor:
            attempt('Power monitor stop', self.rpi_power_monitor.stop)

        if getattr(self, "tracker", None):
            try:
                self.tracker.close()
            except Exception as e:
                logger.error(f"Failed to close localizer bridge: {e}")

        if self.log_manager:
            try:
                self.log_manager.stop(
                    log_dir=self.args.log_dir,
                    tag=self.args.tag,
                    start_times=self.animation_start_times,
                    end_times=self.animation_stop_times,
                    animation_clock_samples=getattr(self, 'animation_clock_samples', []),
                    epoch_clock=getattr(self, 'epoch_clock', None),
                    viewpoint_offsets=self.viewpoint_offsets,
                    reference_offsets=self.reference_offsets,
                    mission_start_time=self.mission_start_time,
                    mission_duration=self.mission_duration,
                    args=vars(self.args),
                )
            except Exception as error:
                cleanup_errors.append(error)
                logger.exception('Log shutdown failed; continuing resource cleanup and disconnect.')

        if self.tracker_process:
            try:
                self.tracker_process.send_signal(signal.SIGINT)
                self.tracker_process.wait(timeout=5)
            except Exception as e:
                logger.error(f"Failed to terminate localizer process: {e}")
        
        if self.blinker_process:
            try:
                self.blinker_process.send_signal(signal.SIGINT)
                self.blinker_process.wait(timeout=5)
            except Exception as e:
                logger.error(f"Failed to terminate blinker process: {e}")

        if self.smooth_controller:
            attempt('Smooth controller stop', self.smooth_controller.stop)

        if self.led:
            attempt('LED stop', self.led.stop)

        if self.servo:
            del self.servo

        attempt('Disconnect', self.disconnect)
        # Fit only after landing, logger closure and disconnect: never run an
        # optimizer in the flight/control or sensor callback thread.
        calibration_pid = getattr(self, '_response_calibration_pid', None)
        if (calibration_pid is not None and not cleanup_errors
                and not getattr(self.args, 'imu_validation_session', None)):
            try:
                from pathlib import Path
                from Interaction.firmware_response_model import fit_completed_calibration
                response_config = (((self.mission or {}).get('Interaction', {}).get('config', {})
                                    .get('wrench_interaction', {}).get('firmware_auto_brake', {})
                                    .get('response_model', {})))
                from Interaction.firmware_response_model import DEFAULT_PATH
                output_path = Path(response_config.get('calibration_file', DEFAULT_PATH))
                if not output_path.is_absolute():
                    output_path = Path(__file__).resolve().parent / output_path
                result = fit_completed_calibration(
                    self.args.drone_id,
                    Path(self.args.log_dir) / (self.args.tag + '.json'), calibration_pid,
                    path=output_path)
                logger.info('Attitude response calibration saved: accepted=%s reason=%s',
                            result['accepted'], result.get('reason', 'passed'))
            except Exception:
                logger.exception('Attitude response fit not saved; existing calibration preserved')
        if cleanup_errors:
            raise cleanup_errors[0]

    def load_manifest(self):
        if not self.args.orchestrated:
            return

        with open('swarm_manifest.yaml', 'r') as f:
            self.manifest = yaml.safe_load(f)

        logger.debug("loaded manifest")

    def configure_battery_threshold(self):
        """Use the manifest's whole-pack voltage, or the legacy 2S default."""
        mission = (self.manifest or {}).get('mission') or {}
        if not isinstance(mission, dict):
            raise ValueError('manifest.mission must be a mapping')
        threshold = self.cfg.MIN_LIHV_VOLT * 2
        source = 'config.MIN_LIHV_VOLT * 2'
        if 'battery_threshold' in mission:
            threshold = mission['battery_threshold']
            source = 'manifest.mission.battery_threshold'
        if (isinstance(threshold, bool) or not isinstance(threshold, (int, float))
                or not math.isfinite(threshold) or threshold <= 0):
            raise ValueError(f'{source} must be a positive finite whole-pack voltage in V')
        if getattr(self.args, 'crazysim', False):
            self.min_voltage = 0.0
            self.battery_threshold_source = 'simulation'
        else:
            self.min_voltage = float(threshold)
            self.battery_threshold_source = source
        logger.info('Low-battery landing threshold: %.2f V (%s; %d consecutive low samples)',
                    self.min_voltage, self.battery_threshold_source,
                    self.battery_critical_consecutive_samples)

    def download_mission_config(self):
        if (getattr(self.args, 'imu_validation_session', None)
                and not self.args.orchestrated):
            self.mission = {
                'name':'estimator_imu_validation', 'takeoff_speed':.5,
                'drones':{self.args.drone_id:{'target':[
                    *self.args.init_pos[:2], self.args.takeoff_altitude]}},
                'Interaction':{'config':{}, 'action':'translation'},
            }
            self.missions = [self.mission]
            return
        if not self.args.orchestrated:
            return

        ip = self.manifest['controller']['ip']
        port = self.manifest['controller']['http_port']
        files = self.manifest['controller'].get('mission_files', [])
        if not files and 'mission_file' in self.manifest['controller']:
            files = [self.manifest['controller']['mission_file']]

        self.missions = []
        for filename in files:
            url = f"http://{ip}:{port}/{filename}"
            logger.info(f"  > Requesting: {url}")

            try:
                with urllib.request.urlopen(url) as response:
                    data = response.read().decode('utf-8')
                    _mission = yaml.safe_load(data)
                    if self.args.drone_id in _mission['drones']:
                        if (
                            (getattr(self.args, 'interaction', False)
                             or getattr(self.args, 'sense', False))
                            and not getattr(self.args, 'intractable_illumination', False)
                            and not _mission.get('Recap')
                            and 'Interaction' not in _mission
                        ):
                            raise ValueError(
                                f'{filename}: --interaction requires an Interaction block; '
                                'for the no-detection hover mission set '
                                'Interaction.config.behavior: prev. '
                                'Check the YAML served by the orchestrator.'
                            )
                        self.missions.append(resolve_mission_profiles(_mission))
                        behavior = _mission.get('Interaction', {}).get('config', {}).get('behavior', 'standard')
                        logger.info('Loaded mission %s: interaction behavior=%s', filename, behavior)
                logger.info(f"  > Download successful: {filename}")

            except urllib.error.URLError as e:
                logger.error(f"  > HTTP Error: {e}")
                raise
        
        if len(self.missions) == 0:
            raise Exception(f"No mission found for drone {self.args.drone_id}")
        else:
            self.mission = self.missions[0]
            from Interaction import fc_kid_active
            self._fc_kid_active = any(fc_kid_active.requested(m) for m in self.missions)
            if self._fc_kid_active:
                fc_kid_active.check_launch(self)
            from Interaction.translation_admittance import configuration, check_launch
            translation = self.mission.get('Interaction', {}).get('config') or {}
            self._translation_admittance = configuration(translation)
            if (self.args.drone_id == 'lb11'
                    and self.mission['drones']['lb11'].get('interaction') == 'pusher'):
                self._translation_admittance = None
            if self._translation_admittance is not None:
                check_launch(self)
            if (getattr(self.args, 'interaction', False) and not getattr(self.args, 'ground_test', False)
                    and self.mission['drones'][self.args.drone_id].get('interaction') == 'pusher'):
                from Interaction.guarded_waypoint import GuardedWaypoint
                if (self.args.drone_id != 'lb11' or not self.args.vicon
                        or self.args.vicon_mode != 'pointcloud' or self.args.droneless):
                    raise ValueError('interaction: pusher requires lb11 with Vicon pointcloud')
                peer = self._get_drone_by_id('lb12')
                if not peer or 'lb12' not in self.mission['drones']:
                    raise ValueError('interaction: pusher requires lb12 in this mission')
                pusher = self.mission['drones']['lb11']
                if 'pusher_waypoint' not in pusher:
                    raise ValueError('interaction: pusher requires lb11.pusher_waypoint')
                self._guarded_waypoint = GuardedWaypoint(
                    pusher['target'][:3], pusher['pusher_waypoint'], peer['init_pos'],
                    self.mission['drones']['lb12']['target'][:3],
                )
                # The single-role aircraft still receives the full interaction policy.
                self.mission = {**self.mission, 'Interaction': {'action': 'pusher', 'config': {}}}
            if getattr(self.args, 'crazysim', False):
                # This marker is injected locally and cannot be supplied by a
                # downloaded hardware mission to bypass flight calibration.
                wrench = (
                    self.mission.setdefault('Interaction', {})
                    .setdefault('config', {})
                    .setdefault('wrench_interaction', {})
                )
                wrench['_crazysim_model_verified'] = True

    def setup_commander(self):
        log_function = self.log_manager.add_log_entry if self.log_manager else None
        
        self.hl_commander = CommandWrapper(
            self.cf.high_level_commander, 
            log_function=log_function, 
            execute=True,
            offset=np.zeros(3),
            start_time=0
        )
        self.ll_commander = CommandWrapper(
            self.cf.commander, 
            log_function=log_function, 
            execute=True,
            offset=np.zeros(3),
            start_time=0
        )

    def check_deck(self):
        if not self.args.check_deck:
            return

        self.cf.param.add_update_callback(group='deck', name=self.args.check_deck, cb=self._deck_callback)
        time.sleep(.5)

        if self.deck_attached_event.wait(timeout=5):
            logger.info("Deck detected")
        else:
            logger.error(f'No {self.args.check_deck} deck detected!')
            exit()

    def setup_smooth_controller(self):
        if self.args.servo or self.args.led:
            self.smooth_controller = SmoothController(rate=self.args.smooth_controller_rate)

    def setup_servo(self):
        if not self.args.servo:
            return

        from servo_pwm import Servo
        offsets = [0, -180] if self.args.servo_type == "H" else [-90, -270]
        ranges = [(0, 180), (180, 360)] if args.servo_type == "H" else [(90, 270), (270, 450)]
        initial_values = (1, 181) if args.servo_type == "H" else (181, 361)

        self.servo = Servo(self.args.servo_count, offsets)
        time.sleep(0.1)
        self.smooth_controller.register_group(
            name="servos",
            initial_values=initial_values,
            callback=self.servo.set_all,
            ranges=ranges,
            offsets=self.args.servo_offsets
        )
        self._set_safe_servo_angles()
        logger.info("servos activated")

    def setup_led(self):
        if not self.args.led:
            return

        from led import LED
        self.led = LED(brightness=self.args.led_brightness, num_pixels=self.args.led_count)
        logger.debug("led activated")

    def setup_motion_capture(self):
        if not self.args.vicon and not self.args.save_vicon:
            return

        from mocap import Mocap

        if self.args.save_vicon:
            on_pose = self._log_mocap
        elif self.args.vicon_full_pose:
            on_pose = self._send_position_orientation
        else:
            on_pose = self._send_position

        self._last_extpos_send_monotonic_s = None
        timing_callback = None
        if getattr(self.args, 'vicon_source_metadata', False):
            self.log_manager.add_log_group('mocap_timing')
            timing_callback = self._log_mocap_timing
        elif getattr(self, 'firmware_auto_brake_enabled', False):
            # Populate wait-return timing without adding an offboard EKF log.
            timing_callback = lambda _timing: None
        elif self.log_manager is not None:
            self.log_manager.add_log_group('mocap_timing')
            timing_callback = self._log_mocap_timing
        mocap_options = {}
        if getattr(self, '_imu_validation_capture', None) is not None:
            mocap_options['host_name'] = self._imu_validation_capture.config['mocap_host']
        self.mocap = Mocap(mocap_system_type=getattr(self.args, 'mocap_type', 'vicon'),
                           host_name=getattr(self.args, 'mocap_ip', '192.168.1.39'),
                           mode=self.args.vicon_mode,
                           timing_callback=timing_callback,
                           source_metadata=getattr(self.args, 'vicon_source_metadata', False),
                           async_callbacks=getattr(self.args, 'vicon_async_callbacks', False), **mocap_options)

        waypoint = getattr(self, '_guarded_waypoint', None)
        if waypoint is not None:
            def on_lb11_pose(frame):
                if waypoint.observe('lb11', frame):
                    on_pose(frame)

            self.mocap.subscribe_point(self.args.init_pos, on_lb11_pose, name='lb11')
            self.mocap.subscribe_point(waypoint.peer_initial_position,
                                       lambda frame: waypoint.observe('lb12', frame), name='lb12')
        elif self.args.vicon_mode == "rigidbody":
            logger.info(f"Subscribing to RigidBody: {self.args.obj_name}")
            self.mocap.subscribe_object(self.args.obj_name, on_pose)
        elif self.args.vicon_mode == "pointcloud":
            logger.info(f"Subscribing to Point closest to: {self.args.init_pos}")
            self.mocap.subscribe_point(self.args.init_pos, on_pose, name=self.args.drone_id)
        else:
            logger.info(f"Subscribing to Point closest to: {self.args.init_pos} in mix mode")
            self.mocap.subscribe_point(self.args.init_pos, on_pose, name=self.args.drone_id)

        self.mocap.start()

        anchor = self.mission.get("anchor", None)
        if getattr(self.args, 'anchor', None) is not None:
            anchor = self.args.anchor

        if anchor:
            logger.info(f"Tracking Anchor: {anchor}")
            self.mocap.set_anchor_point(anchor)

        time.sleep(0.1)
        logger.debug("mocap activated")

    def setup_tracker(self):
        if self.args.tracker or getattr(self.args, "save_tracker", False):
            with open(self.args.localizer_config) as config_file:
                localizer_config = json.load(config_file)
            shm_name = localizer_config.get(
                "shared_memory_name", self.cfg.LOCALIZATION_SHM_NAME)
            if self.args.landing_tile is None:
                drone = (self._get_drone_by_id(self.args.drone_id)
                         if self.args.orchestrated else None)
                self.args.landing_tile = (
                    drone.get("marker_tile") if drone else None
                ) or localizer_config.get("landing_tile", [0, 0])
            self._start_tracker_process()
            try:
                yaw_correction = localizer_config.get("yaw_correction", {})
                if (self.log_manager is not None
                        and yaw_correction.get("enabled", False)):
                    self.log_manager.add_log_group("yaw_correction")
                self.tracker = Tracker(
                    self,
                    shm_name=shm_name,
                    timeout=self.args.localizer_timeout,
                    yaw_correction=yaw_correction,
                    log_manager=self.log_manager,
                    forward_to_fc=not getattr(self.args, "save_tracker", False),
                )
            except Exception:
                self.tracker_process.terminate()
                self.tracker_process.wait(timeout=5)
                raise
            self._set_marker_grid_mode(MyGridRequest.BLINK)
            logger.info("high-rate localizer activated")

    def setup_blinker(self):
        if self.args.marker_id >= 0:
            try:
                self._start_blinker_process()
                logger.debug("blinker activated")
            except Exception as e:
                logger.error(f"Failed to start blinker, skipping: {e}")

    def setup_sockets(self):
        if not self.args.orchestrated:
            return

        ctrl = self.manifest['controller']
        context = zmq.Context()
        self.push_socket = context.socket(zmq.PUSH)
        self.push_socket.connect(f"tcp://{ctrl['ip']}:{ctrl['zmq_ack_port']}")

        self.sub_socket = context.socket(zmq.SUB)
        self.sub_socket.connect(f"tcp://{ctrl['ip']}:{ctrl['zmq_cmd_port']}")
        self.sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        self.poller = zmq.Poller()
        self.poller.register(self.sub_socket, zmq.POLLIN)

        logger.debug("sockets opened")

    def handshake(self, calibration_mission_index=None):
        if not self.args.orchestrated:
            return

        logger.info(f"[{self.args.drone_id}] Sending READY...")
        self.push_socket.send_json({"id": self.args.drone_id, "status": "READY", "battery": self.voltage})

        logger.info(f"[{self.args.drone_id}] Waiting for START...")
        self._servo_calibration_phase = calibration_mission_index
        self._servo_calibration_deadline = None
        try:
            while True:
                deadline = self._servo_calibration_deadline
                if deadline is not None and time.monotonic() >= deadline:
                    self._prepare_for_emergency_landing()
                    raise RuntimeError('servo calibration handshake timed out')
                if self._safe_sleep(1):
                    break
        finally:
            self._servo_calibration_phase = None

        delay = (int(self.args.drone_id.split('lb')[1]) - 1) * self.manifest['mission']['delta_t']
        logger.info(f"[{self.args.drone_id}] Launching in {delay}s...")
        time.sleep(delay)

    def save_init_coord(self):
        if getattr(self.args, 'crazysim', False):
            # CrazySim's position-only bridge initializes the firmware EKF at
            # this known spawn point; no host Vicon process is involved.
            self.init_coord = list(self.args.init_pos)
        elif self.mocap and not self.args.ground_test and not (self.args.skip_landing and self.args.skip_takeoff):
            timeout = float(getattr(self.args, 'mocap_ready_timeout', 15.0))
            deadline = time.monotonic() + timeout
            subject = getattr(self.args, 'obj_name', None) or self.args.drone_id
            logger.info("Waiting up to %.1fs for a tracked Vicon pose for %s", timeout, subject)
            while self.init_coord is None:
                error = getattr(self.mocap, 'dispatch_error', None)
                if error:
                    raise RuntimeError(f'Vicon callback worker failed before readiness: {error}')
                if getattr(self.mocap, 'running', True) is False:
                    raise RuntimeError(f'Vicon receiver stopped before a valid pose for {subject}')
                try:
                    frame = self._get_latest_mocap_frame()
                    position = [float(v) for v in frame['tvec']]
                    stamp = (frame.get('mocap_timing') or {}).get('wait_return_monotonic_s')
                    fresh = stamp is None or 0 <= time.monotonic()-float(stamp) <= .5
                    if len(position) == 3 and all(math.isfinite(v) for v in position) and fresh:
                        self.init_coord = position
                        break
                except (KeyError, IndexError, TypeError, ValueError):
                    pass
                if time.monotonic() >= deadline:
                    status = getattr(self.mocap, 'acquisition_status', {})
                    raise TimeoutError(f'No valid tracked Vicon pose for {subject} within {timeout:g}s; '
                                       f'receiver status={status}. Check object visibility/occlusion, rigid-body name and segment data in Vicon. Drone is not ready; takeoff is blocked.')
                self._safe_sleep(min(.1, max(0., deadline-time.monotonic())))
        elif self.use_flowdeck:
            self.init_coord = self.args.init_pos

    def takeoff(self):
        if self.args.ground_test:
            return
        if self.args.skip_takeoff:
            self.flying = True
            return
        if (self._is_interaction_application()
                or getattr(self.args, 'hover', False)):
            self.log_manager.start()

        takeoff_speed = (self.mission or {}).get("takeoff_speed", 0.5)
        if not math.isfinite(takeoff_speed) or takeoff_speed <= 0:
            raise ValueError("takeoff speed must be positive")
        if (getattr(self, "tracker", None)
                and not getattr(self.args, "save_tracker", False)):
            self._takeoff_with_localizer(takeoff_speed)
            return

        staged_vicon = (getattr(self.args, 'vicon', False)
                        and self.args.takeoff_altitude > VICON_INITIAL_TAKEOFF_HEIGHT)
        initial_altitude = self.args.takeoff_altitude
        if staged_vicon:
            initial_altitude = VICON_INITIAL_TAKEOFF_HEIGHT
            takeoff_speed = VICON_INITIAL_TAKEOFF_SPEED
        elif getattr(self.args, 'vicon', False):
            takeoff_speed = min(takeoff_speed, MAX_VICON_TAKEOFF_SPEED)
        logger.info(f"Taking off to {initial_altitude}m at {takeoff_speed}m/s ...")
        if getattr(self, '_imu_validation_capture', None) is not None:
            self._imu_validation_capture.wait_until_fly_ready()
        self.flying = True
        t = initial_altitude / takeoff_speed
        if getattr(self.args, 'imu_validation_session', None):
            # This workflow keeps the aircraft powered to retain the IMU
            # session. LL ownership can survive a previous flight/connection.
            # Confirm a fresh takeoff plan before releasing that priority;
            # notify alone could resume an old plan or a stopped planner.
            handoff_to_high_level(
                self.ll_commander, self.hl_commander, 'takeoff',
                initial_altitude, t, yaw=self.args.init_yaw,
                dry_run=self.args.droneless,
            )
            logger.info('IMU validation takeoff accepted; high-level control active')
        else:
            self.hl_commander.takeoff(
                initial_altitude, t, yaw=self.args.init_yaw)
        self._safe_sleep(t + 1)
        if staged_vicon:
            self._finish_vicon_takeoff(self.hl_commander)

    def _finish_vicon_takeoff(self, commander):
        """Continue from the 1 m Vicon takeoff stage to the mission altitude."""
        speed = min((self.mission or {}).get('takeoff_speed', 0.5),
                    MAX_VICON_TAKEOFF_SPEED)
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("takeoff speed must be positive")
        duration = max(0.5, (self.args.takeoff_altitude
                             - VICON_INITIAL_TAKEOFF_HEIGHT) / speed)
        logger.info("Continuing Vicon takeoff to %.3fm at %.3fm/s",
                    self.args.takeoff_altitude, speed)
        commander.go_to(self.init_coord[0], self.init_coord[1],
                        self.args.takeoff_altitude, self.args.init_yaw,
                        duration, relative=False)
        self._safe_sleep(duration + 1)

    def _takeoff_with_localizer(self, speed):
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("takeoff speed must be positive")
        initial = self.tracker.wait_for(
            [LocalizerState.INITIAL_POSE_READY], self.args.localizer_timeout)
        self._set_marker_grid_mode(initial.mygrid_request)
        if not initial.pose_valid or initial.initial_pose_generation == 0:
            raise RuntimeError("localizer did not publish a valid initial pose")

        x, y, z = initial.position
        yaw = initial.initial_yaw
        if not all(math.isfinite(value) for value in (x, y, z, yaw)):
            raise RuntimeError("localizer published a non-finite initial pose")
        self._set_initial_position(x, y, z, yaw)
        logger.info(
            "Resetting EKF before acknowledging localizer generation %d",
            initial.initial_pose_generation,
        )
        reset_estimator_and_acknowledge(
            self.cf,
            initial.initial_pose_generation,
            self.tracker.acknowledge_initial_pose,
        )
        tracking = self.tracker.wait_for(
            [LocalizerState.TAKEOFF_TRACKING, LocalizerState.HYPERGRID_ACQUIRE,
             LocalizerState.HYPERGRID_TRACKING],
            self.args.localizer_timeout,
        )
        logger.info("Localizer handshake complete; waiting for EKF convergence")
        try:
            wait_for_position_estimator(self.cf, self.args.localizer_timeout)
        except TimeoutError as error:
            latest = self.tracker.latest()
            if latest is None:
                localizer_status = "localizer_output=none"
            else:
                localizer_status = (
                    f"localizer_state={latest.state.name}, "
                    f"pose_valid={latest.pose_valid}, "
                    f"pose_sequence={latest.pose_sequence}, "
                    f"feature_count={latest.feature_count}"
                )
            raise TimeoutError(f"{error}; {localizer_status}") from error
        logger.info("EKF position estimate converged")
        self._set_marker_grid_mode(tracking.mygrid_request)

        threshold = tracking.acquisition_height
        if not math.isfinite(threshold) or threshold <= 0:
            raise RuntimeError("localizer published an invalid acquisition height")
        if self.args.takeoff_altitude + 1e-3 < threshold:
            raise ValueError(
                f"takeoff altitude {self.args.takeoff_altitude:.3f} m is below "
                f"the HyperGrid acquisition height {threshold:.3f} m"
            )

        self.init_coord = [x, y, z]
        self.args.init_yaw = yaw
        self.flying = True
        duration = max(0.5, abs(threshold - z) / speed)
        logger.info(f"Taking off to HyperGrid acquisition height {threshold:.3f}m")
        self.hl_commander.takeoff(threshold, duration, yaw=yaw)
        self._safe_sleep(duration + 0.5)

        hypergrid = self.tracker.wait_for(
            [LocalizerState.HYPERGRID_TRACKING], self.args.localizer_timeout)
        self._set_marker_grid_mode(hypergrid.mygrid_request)
        if self.args.takeoff_altitude > threshold + 1e-3:
            speed = min(speed, MAX_TRACKER_TAKEOFF_SPEED)
            duration = max(0.5, (self.args.takeoff_altitude - threshold) / speed)
            self.hl_commander.go_to(
                x, y, self.args.takeoff_altitude, yaw, duration, relative=False)
            self._safe_sleep(duration + 0.5)

    def _set_marker_grid_mode(self, request):
        mode = {
            MyGridRequest.BLINK: "blink",
            MyGridRequest.STATIC: "static",
            MyGridRequest.OFF: "off",
        }[MyGridRequest(request)]
        if mode == self._marker_grid_mode:
            return
        if self.args.orchestrated:
            self.push_socket.send_json({
                "id": self.args.drone_id,
                "status": "MARKER_GRID_MODE",
                "mode": mode,
            })
        self._marker_grid_mode = mode
        logger.info(f"MyGrid mode -> {mode}")

    def land(self):
        if getattr(getattr(self, 'cf', None), 'link', True) is None:
            # cflib clears both the link and parameter TOC after link loss.
            # Do not send commands or claim a landing acknowledgement then.
            raise ConnectionError('Cannot command or confirm landing: Crazyflie link is disconnected')
        if self.args.skip_landing:
            self._send_landing_confirmation(self.voltage)
            return

        # A sticky flight-log failure must abort the experiment, not prevent
        # its existing landing commands from reaching the vehicle. The clone
        # preserves payload/offset/execute semantics; normal commands still fail.
        commander = self.hl_commander
        if isinstance(commander, CommandWrapper):
            commander = commander.for_safety_cleanup()
        low_level = self.ll_commander
        if isinstance(low_level, CommandWrapper):
            low_level = low_level.for_safety_cleanup()
        handoff_dry_run = all(isinstance(c, CommandWrapper) and c.execution is False
                              for c in (low_level, commander))
        self.cf.param.set_value_raw('stabilizer.controller', 0x08, 1)
        voltage = self.voltage
        voltage_str = f"{voltage:.2f}V" if voltage is not None else "NA"
        logger.info(f"Landing... Battery: {voltage_str}")
        def landing_position():
            position = (None, None, None)
            if self.log_manager:
                position = tuple(self.log_manager.get_latest_cf_log_data(
                    'VEL_POS', 'stateEstimate.' + axis) for axis in ('x', 'y', 'z'))
                if all(v is not None and math.isfinite(v) for v in position):
                    return position
                # Interaction missions use compressed kinematics or POS_ACC,
                # rather than the legacy VEL_POS subscription.
                for group in ('FIRMWARE_KIN', 'POS_ACC'):
                    stamp = self.log_manager.get_latest_group_log_time(group)
                    if (not isinstance(stamp, (float, int)) or not math.isfinite(stamp)
                            or not -.02 <= time.time() - stamp <= .1):
                        continue
                    packet, _ = self.log_manager.get_nearest_group_log_data(group, stamp)
                    if not packet:
                        continue
                    try:
                        if group == 'FIRMWARE_KIN':
                            position = tuple(decode_kinematic_packet(packet)[0])
                        else:
                            position = tuple(packet['stateEstimate.' + axis]
                                             for axis in ('x', 'y', 'z'))
                    except (KeyError, TypeError, ValueError):
                        continue
                    if len(position) == 3 and all(math.isfinite(v) for v in position):
                        return position
            if getattr(self, 'mocap', None):
                frame = self._get_latest_mocap_frame()
                if (frame and isinstance(frame.get('time'), (int, float))
                        and -.02 <= time.time() - frame['time'] <= .1):
                    position = frame['tvec']
                    if len(position) == 3 and all(math.isfinite(v) for v in position):
                        return tuple(position)
            return None, None, None

        current_x, current_y, current_z = landing_position()

        if self.flying:
            takeoff_speed = (self.mission or {}).get("takeoff_speed", 0.5)
            if not math.isfinite(takeoff_speed) or takeoff_speed <= 0:
                logger.error("Invalid landing speed; using 0.5 m/s")
                takeoff_speed = 0.5
            dt = self.args.takeoff_altitude / takeoff_speed
            height = 0.1 if self.args.vicon or self.use_flowdeck else 0.02
            # Inline (not localizer_tracking_lost) so land() stays
            # self-contained; `is True` rejects mock trackers.
            lost_event = getattr(getattr(self, 'tracker', None), 'tracking_lost', None)
            tracking_lost = (callable(getattr(lost_event, 'is_set', None))
                             and lost_event.is_set() is True)
            if (getattr(self, "tracker", None)
                    and not getattr(self.args, "save_tracker", False)
                    and not tracking_lost):
                self._land_with_localizer(commander, height, takeoff_speed)
                self.flying = False
                self._send_landing_confirmation(voltage)
                return
            if tracking_lost:
                # No position source: descend where the EKF last placed the
                # vehicle. Returning to the takeoff spot would dead-reckon
                # across the room on IMU drift.
                logger.warning('Localizer tracking lost; landing in place at '
                               'the current estimate (%s, %s, %s)',
                               current_x, current_y, current_z)
                if isinstance(current_z, (int, float)) and math.isfinite(current_z):
                    dt = max(1.0, (current_z - height) / takeoff_speed)
            # Other stop reasons use an acknowledged return-to-takeoff plan.
            # Disable further automatic release plans before handing ownership back.
            if getattr(self, 'firmware_auto_brake_enabled', False):
                self.cf.param.set_value('hlCommander.pRelAuto', '0')
            if getattr(self.args, 'crazysim', False):
                self.cf.param.set_value('hlCommander.pRelVel', '0')
            try:
                # A guarded waypoint abort must descend without another horizontal leg.
                if (getattr(self, '_guarded_waypoint', None) is None
                        and not tracking_lost and self.init_coord is not None
                        and all(v is not None and math.isfinite(v)
                                for v in (current_x, current_y, current_z))):
                    initial_x, initial_y, _ = self.init_coord
                    if not all(math.isfinite(v) for v in (initial_x, initial_y)):
                        raise HandoffError('Takeoff XY is invalid')
                    logger.info('Returning to takeoff XY (%.3f, %.3f) at %.3f m before landing',
                                initial_x, initial_y, current_z)
                    dist = ((initial_x - current_x) ** 2 + (initial_y - current_y) ** 2) ** 0.5
                    return_duration = max(1.0, 2 * dist + 0.1)
                    # Pre-arm the HLC plan and wait for its firmware ACK BEFORE
                    # lowering LL priority. notify alone is not a hover command.
                    handoff_to_high_level(
                        low_level, commander, 'go_to', initial_x, initial_y,
                        current_z, math.radians(self.args.init_yaw),
                        return_duration, relative=False, dry_run=handoff_dry_run,
                    )
                    time.sleep(return_duration + 0.5)
                handoff_to_high_level(low_level, commander, 'land', height, dt,
                                      dry_run=handoff_dry_run)
                logger.info(f"Landing duration: {dt} seconds")
                # Give Vicon landing three extra seconds before motor shutdown.
                time.sleep(dt + (4 if self.args.vicon else 1))
                commander.stop()
            except HandoffError:
                logger.exception('HLC handoff failed; using streamed low-level descent')
                # A return-to-origin trajectory might already have completed.
                # Do not reuse its entry XY for fallback position control.
                current_x, current_y, current_z = landing_position()
                self._land_with_low_level(
                    low_level, current_x, current_y, current_z, height, dt,
                )
            self.flying = False

        self._send_landing_confirmation(voltage)

    def _land_with_localizer(self, commander, height, speed):
        latest = self.tracker.latest()
        if latest is None or not latest.pose_valid or self.init_coord is None:
            logger.info("no valid localizer pose is available for landing")
            commander.land(height, 3)
            time.sleep(4)
            commander.stop()
            return

        threshold = latest.acquisition_height
        initial_x, initial_y, _ = self.init_coord
        current_x, current_y, current_z = latest.position
        if (not math.isfinite(threshold) or threshold <= height or speed <= 0
                or not all(math.isfinite(value) for value in (
                    initial_x, initial_y, current_x, current_y, current_z))):
            raise ValueError("invalid localizer landing geometry")
        yaw = self.args.landing_yaw
        self._set_marker_grid_mode(MyGridRequest.STATIC)

        distance_1 = math.sqrt((initial_x - current_x) ** 2 + (initial_y - current_y) ** 2)
        duration_1 = max(1.5, distance_1 / speed)
        logger.info(f"Returning to landing tile")
        commander.go_to(
            initial_x, initial_y, current_z, yaw, duration_1, relative=False)
        time.sleep(duration_1 + 2)

        land_speed = speed * 0.5
        distance_2 = abs(threshold - current_z)
        duration_2 = max(1.5, distance_2 / land_speed)
        logger.info(f"Returning to MyGrid acquisition height {threshold:.3f}m")
        commander.go_to(
            initial_x, initial_y, threshold, yaw, duration_2, relative=False)
        time.sleep(duration_2)

        # Keep tracking the HyperGrid until the vehicle has reached the
        # acquisition height. The MyGrid was enabled before the move, so it is
        # already static when this request lets the localizer associate the
        # landing tile.
        self.tracker.request_landing(self.args.landing_tile)

        try:
            landing = self.tracker.wait_for(
                [LocalizerState.LANDING_TRACKING], self.args.localizer_timeout)
            self._set_marker_grid_mode(landing.mygrid_request)
        except TimeoutError:
            logger.warning("MyGrid was not acquired at the landing threshold")

        duration = max(2.0, (threshold - height) / land_speed)
        commander.land(height, duration, yaw=yaw)
        logger.info(f"Landing duration: {duration} seconds")
        time.sleep(duration + 1)
        commander.stop()

    def _land_with_low_level(self, commander, x, y, z, height, duration):
        """Bounded fallback when the HLC cannot acknowledge a landing plan.

        Keep sending at 50 Hz, including the settling time. Never notify or
        wait for a high-level trajectory in this path. Link/send failures still
        propagate: successful host execution is not proof of physical landing.
        """
        position_valid = all(v is not None and math.isfinite(v) for v in (x, y, z))
        start_z = float(z) if z is not None and math.isfinite(z) else float(self.args.takeoff_altitude)
        duration = max(float(duration), 2.0)
        settling_time = 4.0 if getattr(self.args, 'vicon', False) else 1.0
        started = time.monotonic()
        while True:
            elapsed = time.monotonic() - started
            z_command = start_z + (height - start_z) * min(elapsed / duration, 1.0)
            if position_valid:
                commander.send_position_setpoint(x, y, z_command, self.args.init_yaw)
            else:
                commander.send_zdistance_setpoint(0.0, 0.0, 0.0, z_command)
            if elapsed >= duration + settling_time:
                break
            time.sleep(0.02)
        commander.send_stop_setpoint()

    def _recap_takeoff(self):
        """Takeoff for a Recap iteration (flight-only, no log-start side-effects)."""
        if self.args.ground_test or self.args.skip_takeoff:
            self.flying = True
            return
        logger.info(f"[Recap] Taking off to {self.args.takeoff_altitude}m ...")
        self.flying = True
        speed = 0.5
        altitude = self.args.takeoff_altitude
        staged_vicon = (getattr(self.args, 'vicon', False)
                        and altitude > VICON_INITIAL_TAKEOFF_HEIGHT)
        if staged_vicon:
            altitude = VICON_INITIAL_TAKEOFF_HEIGHT
            speed = VICON_INITIAL_TAKEOFF_SPEED
        elif getattr(self.args, 'vicon', False):
            speed = min(speed, MAX_VICON_TAKEOFF_SPEED)
        t = altitude / speed
        self.cf.high_level_commander.takeoff(
            altitude, t, yaw=self.args.init_yaw)
        self._safe_sleep(t + 1)
        if staged_vicon:
            self._finish_vicon_takeoff(self.cf.high_level_commander)
        # Refresh init_coord so land() can return to the right spot.
        # if self.mocap:
        #     self.init_coord = self._get_latest_mocap_frame()["tvec"]

    def _recap_land(self):
        """Land after a Recap iteration and wait for the drone to settle."""
        if self.args.skip_landing:
            return
        logger.info("[Recap] Landing...")
        z = self.args.takeoff_altitude
        if self.init_coord:
            x, y, z = self._get_latest_mocap_frame()["tvec"]
            xi, yi, _ = self.init_coord
            dist = ((xi - x) ** 2 + (yi - y) ** 2) ** 0.5
            dt = 2 * dist
            self.hl_commander.go_to(xi, yi, z, self.args.init_yaw, dt, relative=False)
            time.sleep(dt + 0.5)
        if self.flying:
            dt = z * 6
            self.cf.high_level_commander.land(0.12, dt)
            time.sleep(dt + (4 if getattr(self.args, 'vicon', False) else 1))
            self.cf.high_level_commander.stop()
            self.flying = False
        # Brief pause between iterations so the drone can fully settle.
        time.sleep(2)

    def setup_logging(self):
        from Interaction.contact_validation_capture import validate_capture_request
        from Interaction.potentiometer_logging import validate_potentiometer_recording
        validate_capture_request(getattr(self, 'mission', None), self.args)
        validate_potentiometer_recording(getattr(self, 'mission', None), self.args)
        if not self.args.log:
            return

        logger.info("Setting up logging...")
        if self.args.illumination:
            from log_manager import IlluminationLogger
            self.log_manager = IlluminationLogger(verbose=self.args.verbose)
            self.log_manager.start()
            if not self.args.droneless:
                log_vars = dict(
                    self.cfg.LOCALIZATION_LOG_VARS
                    if getattr(self.args, 'cf_log_profile', 'localization') == 'localization'
                    else self.cfg.TUNING_LOG_VARS
                )
                if (getattr(self.args, "tracker", False)
                        or getattr(self.args, "save_tracker", False)):
                    log_vars[Tracker.ATTITUDE_LOG_GROUP] = {
                        **log_vars[Tracker.ATTITUDE_LOG_GROUP],
                        "log_period_ms": Tracker.ATTITUDE_LOG_PERIOD_MS,
                    }
                if self.use_flowdeck:
                    log_vars["MOTION"] = self.cfg.MOTION
                    log_vars["KAL_FLOW"] = self.cfg.KAL_FLOW
                self.log_manager.init_cf_logger(self.cf, log_vars, self.args.cf_log_period)
            self.log_manager.add_log_group("frames")
            self.log_manager.add_log_group("anchor_frames")
            self.log_manager.add_log_group("commands")
            self.log_manager.add_log_group("events")

        elif getattr(self.args, 'hover', False):
            from log_manager import IlluminationLogger
            self.log_manager = IlluminationLogger(verbose=self.args.verbose)
            self.log_manager.start()
            if not self.args.droneless:
                log_vars = dict(
                    self.cfg.LOCALIZATION_LOG_VARS
                    if getattr(self.args, 'cf_log_profile', 'localization') == 'localization'
                    else self.cfg.TUNING_LOG_VARS
                )
                if (getattr(self.args, "tracker", False)
                        or getattr(self.args, "save_tracker", False)):
                    log_vars[Tracker.ATTITUDE_LOG_GROUP] = {
                        **log_vars[Tracker.ATTITUDE_LOG_GROUP],
                        "log_period_ms": Tracker.ATTITUDE_LOG_PERIOD_MS,
                    }
                self.log_manager.init_cf_logger(
                    self.cf, log_vars, self.args.cf_log_period
                )
            self.log_manager.add_log_group("frames")
            self.log_manager.add_log_group("commands")
            self.log_manager.add_log_group("events")

        elif self._is_interaction_application():
            from Interaction.log_manager import InteractionLogger
            self.log_manager = InteractionLogger(controller_args=self.args)
            if not self.args.droneless:
                select_log_vars = getattr(
                    self.cfg,
                    (
                        'log_vars_for_crazysim'
                        if getattr(self.args, 'crazysim', False)
                        else 'log_vars_for_mission'
                    ),
                    lambda _mission: self.cfg.LOG_VARS,
                )
                selected = select_log_vars(self.mission)
                from Interaction.curve_logging import curve_log_config, curve_state_log_vars
                curve_config = curve_log_config(self.mission)
                if curve_config.get('enabled', False):
                    events_enabled = not getattr(self.args, 'calibrate', False)
                    if events_enabled and (not getattr(self, 'firmware_auto_brake_enabled', False)
                            or self.firmware_auto_brake_mode != 'scurve'
                            or (not self.firmware_response_model_config.get('enabled', False)
                                and getattr(self, 'firmware_brake_command_mode', 'attitude') != 'velocity'
                                and not getattr(self, '_firmware_analytic_expected', {}))):
                        raise ValueError('curve events require enabled firmware scurve braking '
                                         'with velocity, analytic_profile, or calibrated attitude execution')
                    from Interaction.curve_logging import CurveRecorder, curve_protocol_version, VERSION
                    from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
                    protocol_version = VERSION
                    if events_enabled:
                        if 'curveVer' not in self.cf.param.toc.toc.get('hlCommander', {}):
                            raise RuntimeError('firmware lacks curve event logging protocol')
                        protocol_version = curve_protocol_version(self.cf)
                        confirm_firmware_mode_parameters(self.cf.param, expected={
                            'hlCommander.curveVer':protocol_version})
                    if 'curveLog' in self.cf.param.toc.toc.get('hlCommander', {}):
                        self.cf.param.set_value('hlCommander.curveLog', '0')
                    self.log_manager.curve_recorder = CurveRecorder(self.cf,self.log_manager,
                        directory=self.args.log_dir,tag=self.args.tag,
                        user_id=curve_config.get('user_id'),trial_id=curve_config.get('trial_id'),
                        events_enabled=events_enabled,protocol_version=protocol_version)
                    if events_enabled:
                        self.cf.param.set_value('hlCommander.curveLog', '1')
                    residual_logging = events_enabled and bool(getattr(
                        self, '_firmware_analytic_expected', {}).get('hlCommander.pRelCompB'))
                    if residual_logging:
                        toc = getattr(getattr(self.cf.log, 'toc', None), 'toc', {})
                        if any(k not in toc.get('pRelComp', {}) for k in ('bx', 'by')):
                            raise RuntimeError('firmware lacks acceleration residual telemetry')
                    selected = curve_state_log_vars(selected, events_enabled=events_enabled,
                                                    acceleration_residual=residual_logging)
                elif 'curveLog' in self.cf.param.toc.toc.get('hlCommander', {}):
                    self.cf.param.set_value('hlCommander.curveLog', '0')
                from Interaction.calibration_contact_logging import (
                    is_plain_xyz_calibration, configure_calibration_capture,
                )
                if is_plain_xyz_calibration(self.args):
                    selected = configure_calibration_capture(
                        self.log_manager, self.cf, selected, self.mission, self.args,
                    )
                from Interaction.contact_validation_capture import configure_contact_validation_capture
                selected = configure_contact_validation_capture(
                    self.log_manager, self.cf, selected, self.mission, self.args,
                )
                from Interaction.estimator_hover_live import add_capture_logs
                selected = add_capture_logs(selected, self.mission, self.cf, self.args)
                if getattr(self, '_fc_kid_active', False):
                    from Interaction import fc_kid_active
                    selected = fc_kid_active.mission_logs(self.cf, selected)
                elif getattr(self, '_translation_admittance', None) is not None:
                    from Interaction.translation_admittance import mission_logs
                    selected = mission_logs(self.cf, selected)
                self.log_manager.init_cf_logger(
                    self.cf, selected,
                    self.args.cf_log_period,
                )
            # level_coast needs Vicon KF for its handoff gate and position
            # motion policy, even though its detector uses onboard state.
            # The other onboard wrench paths opt in through free-stop config.
            self.log_manager.add_log_group(
                "frames", kf=(
                    not self._uses_onboard_wrench_state()
                    or self._uses_vicon_velocity_for_free_stop()
                    or (getattr(self, 'mission', None) or {}).get(
                        'Interaction', {}).get('config', {}).get('behavior') == 'level_coast'
                ),
                # Only firmware-owned interaction opts into the same Pi
                # receipt-time basis as its onboard Vicon mirror. Preserve
                # other missions' existing fixed-step velocity behavior.
                kf_use_mocap_elapsed_dt=getattr(
                    self, 'firmware_auto_brake_enabled', False),
            )
            self.log_manager.add_log_group("events")
            self.log_manager.add_log_group("commands")
            self.log_manager.add_log_group("configs")
            self.log_manager.add_log_group("wrench_observer")
            self.log_manager.add_log_group("git")


        else:
            raise Exception(
                "No mode is passed. Passing --illumination, --interaction, "
                "--calibrate, --braking-test, --mpc, or --hover is required."
            )

        logger.debug("logging activated")

    def setup_force_sensor(self):
        """Start the Arduino potentiometer reader for sensor-backed runs."""
        from Interaction.potentiometer_logging import configure_potentiometer_recording
        sample_callback = configure_potentiometer_recording(
            self.log_manager, getattr(self, 'mission', None), self.args)
        if not getattr(self.args, 'sense', False):
            return

        from Interaction.potentiometer_force_sensor import (
            PotentiometerForceSensor,
        )

        self.force_sensor = PotentiometerForceSensor(
            port=self.args.sense_port,
            baud=self.args.sense_baud,
            spring_constant_n_per_mm=self.args.sense_spring_constant,
            max_extension_mm=self.args.sense_max_extension,
            sample_callback=sample_callback,
        )
        self.force_sensor.start(startup_timeout_s=self.args.sense_startup_timeout)
        if not getattr(self.args, 'crazysim', False):
            from Interaction.rpi_power_monitor import RaspberryPiPowerMonitor
            self.rpi_power_monitor = RaspberryPiPowerMonitor(
                poll_interval_s=self.args.sense_power_poll_interval,
            )
            self.rpi_power_monitor.start()
            self.force_sensor.rpi_power_monitor = self.rpi_power_monitor
        sample = self.force_sensor.latest()
        power_sample = (
            None if self.rpi_power_monitor is None
            else self.rpi_power_monitor.latest()
        )
        logger.info(
            "Potentiometer force sensor ready on %s: compression %.3f mm, "
            "length %.3f mm, %.3f N; "
            "Arduino Vcc: %s; RPi power flags: %s",
            self.args.sense_port,
            sample.compression_mm,
            sample.length_mm,
            sample.force_n,
            (
                "unavailable"
                if sample.supply_voltage_v is None
                else f"{sample.supply_voltage_v:.3f} V"
            ),
            (
                "unavailable"
                if power_sample is None else f"0x{power_sample.flags:x}"
            ),
        )

    def _uses_onboard_wrench_state(self):
        if not self._is_interaction_application():
            return False
        wrench_config = (
            (self.mission or {}).get('Interaction', {})
            .get('config', {})
            .get('wrench_interaction')
        )
        translation_config = (
            (self.mission or {}).get('Interaction', {}).get('config', {})
        )
        detection_method = translation_config.get('detection_method')
        if detection_method is None:
            detection_method = (
                (
                    'momentum_impulse'
                    if wrench_config.get('state_source') == 'onboard'
                    else 'mocap_wrench'
                )
                if wrench_config is not None else 'velocity'
            )
        return (
            wrench_config is not None
            and (translation_config.get('behavior') == 'level_coast'
                 or detection_method == 'momentum_impulse')
            and wrench_config.get('state_source') == 'onboard'
        )

    def _uses_vicon_velocity_for_free_stop(self):
        if not self._uses_onboard_wrench_state():
            return False
        handoff = (
            (self.mission or {}).get('Interaction', {})
            .get('config', {}).get('wrench_interaction', {})
            .get('control_handoff', {})
        )
        return bool(
            handoff.get('coast_jerk_limited_free_stop_enabled', False)
            and handoff.get(
                'coast_jerk_limited_use_vicon_velocity_reference', False
            )
        )

    def verify_onboard_wrench_logging(self):
        """Fail before arming if required onboard-state logs are unavailable."""
        if not self._uses_onboard_wrench_state():
            return
        from Interaction.specific_force_runtime import requested, IMU_GROUP, IMU_FIELDS
        specific_force_requested = requested(self.mission)
        subscribed = getattr(self.log_manager, 'cf_log_data', None) or {}
        compressed = 'FIRMWARE_KIN' in subscribed
        if compressed:
            required = {
                'FIRMWARE_KIN': tuple(
                    f'stateEstimateZ.{field}' for field in (
                        'x', 'y', 'z', 'vx', 'vy', 'vz', 'quat',
                        'rateRoll', 'ratePitch', 'rateYaw')),
                'FIRMWARE_ACT': (
                    'stateEstimateZ.ax', 'stateEstimateZ.ay',
                    'stateEstimateZ.az', 'motor.m1', 'motor.m2',
                    'motor.m3', 'motor.m4', 'pm.vbat',
                ),
            }
        else:
            required = {
                'VEL_ORI': (
                    'stateEstimate.vx', 'stateEstimate.vy', 'stateEstimate.vz',
                    'stateEstimate.roll', 'stateEstimate.pitch', 'stateEstimate.yaw',
                ),
                'POS_ACC': (
                    'stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z',
                ),
                'RATE_EST': (
                    'stateEstimateZ.rateRoll',
                    'stateEstimateZ.ratePitch',
                    'stateEstimateZ.rateYaw',
                ),
                'MOT_BAT': (
                    'motor.m1', 'motor.m2', 'motor.m3', 'motor.m4', 'pm.vbat',
                ),
            }
        if onboard_yaw_log_required(self.mission):
            required['YAW_CTL'] = (
                'controller.cmd_yaw', 'controller.r_yaw',
            )
        if specific_force_requested:
            required[IMU_GROUP] = IMU_FIELDS
        from Interaction.position_handoff import handoff_enabled
        translation = self.mission.get('Interaction', {}).get('config', {})
        if (handoff_enabled(translation) and
                (translation.get('level_coast') or {}).get('coast_command_mode') == 'scurve'):
            required['POSITION_HANDOFF'] = ('controller.roll', 'controller.pitch')
        from Interaction.terminal_shadow import log_groups as terminal_shadow_logs
        from Interaction.impulse_stop import log_groups as impulse_stop_logs
        from Interaction.push_force_rendering import log_groups as push_force_logs
        diagnostic_groups = (terminal_shadow_logs(self.mission) | impulse_stop_logs(self.mission)
                             | push_force_logs(self.mission))
        for name, fields in diagnostic_groups.items():
            required[name] = tuple(field for field in fields if field != 'log_period_ms')
        run = getattr(self.args, 'contact_attitude_run', None)
        if run in (2, 3):
            required.update({
                'GYRO_1KHZ': (
                    'contactImu.gx', 'contactImu.gy', 'contactImu.gz',
                    'contactImu.ax', 'contactImu.ay', 'contactImu.az',
                    'contactImu.px', 'contactImu.py', 'contactImu.pz',
                    'contactImu.vx', 'contactImu.vy', 'contactImu.vz',
                    'contactImu.epoch',
                ),
            })
        logger.info('Verifying onboard interaction state logs...')
        deadline = time.monotonic() + 5.0
        missing = []
        while time.monotonic() < deadline:
            missing = []
            for group_name, variable_names in required.items():
                try:
                    values = self.log_manager.get_latest_group_log_data(group_name)
                except (KeyError, TypeError):
                    values = {}
                for variable_name in variable_names:
                    value = values.get(variable_name)
                    if not isinstance(value, (int, float)) or not np.isfinite(value):
                        missing.append(f'{group_name}.{variable_name}')
            if compressed and not missing:
                try:
                    kin_time = self.log_manager.get_latest_group_log_time(
                        'FIRMWARE_KIN')
                    kin, _ = self.log_manager.get_nearest_group_log_data(
                        'FIRMWARE_KIN', kin_time)
                    kin_timing, _ = (
                        self.log_manager.get_nearest_group_log_metadata(
                            'FIRMWARE_KIN', kin_time))
                    actuator, pair_skew = (
                        self.log_manager.get_nearest_group_log_data_by_cf_timestamp(
                            'FIRMWARE_ACT', kin_timing['cf_timestamp_ms']))
                    decode_kinematic_packet(kin)
                    validate_actuator_packet(actuator)
                    if (pair_skew is None or not np.isfinite(pair_skew)
                            or pair_skew < 0.0
                            or pair_skew > MAX_PAIR_SKEW_S):
                        missing.append('FIRMWARE_KIN/FIRMWARE_ACT pair skew')
                except (AttributeError, KeyError, TypeError, ValueError,
                        OverflowError):
                    missing.append('FIRMWARE_KIN/FIRMWARE_ACT decoded pair')
            handle = getattr(self, '_contact_attitude_shadow_prearm', None)
            if specific_force_requested and not missing:
                from Interaction.specific_force_runtime import SpecificForceTelemetry
                try:
                    state = InteractionsControl._get_synchronized_onboard_wrench_state(self)
                    reader = SpecificForceTelemetry(
                        self.mission['Interaction']['config']['wrench_interaction'])
                    if state is None or reader.read(self.log_manager, state, time.time()) is None:
                        missing.append('MODEL_IMU device-time pair')
                except (AttributeError, KeyError, TypeError, ValueError, RuntimeError):
                    missing.append('MODEL_IMU valid raw sample')
            if handle is not None:
                missing.extend(
                    f'listener.{group_name}'
                    for group_name in handle.missing_seen_groups()
                )
            if not missing:
                if handle is not None:
                    handle.mark_verified()
                logger.info('Onboard interaction state logs are ready')
                return
            time.sleep(0.05)
        raise RuntimeError(
            'Required onboard interaction logs did not start: '
            + ', '.join(missing)
        )

    def setup_battery_watcher(self):
        self.bat_logger = LogConfig(name='Battery', period_in_ms=1000)

        self.bat_logger.add_variable("pm.vbat", "float")

        self.cf.log.add_config(self.bat_logger)
        self.bat_logger.data_received_cb.add_callback(self._watch_battery)
        self.bat_logger.start()

        logger.info("Waiting for initial battery reading...")
        while self.voltage is None:
            time.sleep(0.1)

        logger.debug("logging activated")

    def _prepare_offboard_yaw_damping(self, *, recover_only=False):
        from pathlib import Path
        import hashlib
        from Interaction.offboard_yaw_damping import (
            OffboardYawDamping, YAW_ANGLE_GAINS, YAW_RATE_GAINS,
            DEFAULT_YAW_RATE_DEADBAND_DEG_S,
        )
        translation = (self.mission or {}).get('Interaction', {}).get('config', {})
        selected = translation.get('behavior') == 'level_coast'
        enabled = selected and (translation.get('level_coast') or {}).get('yaw_rate_damping', False)
        if type(enabled) is not bool:
            raise ValueError('level_coast.yaw_rate_damping must be boolean')
        identity = getattr(self.args, 'drone_id', None)
        if identity is None:
            if enabled:
                raise ValueError('yaw damping requires a drone_id for parameter recovery')
            return
        identity = str(identity)
        key = hashlib.sha256(identity.encode()).hexdigest()[:16]
        path = Path(__file__).resolve().parent / 'cache' / f'yaw-gains-{key}.json'
        deadband = (translation.get('level_coast') or {}).get(
            'yaw_rate_deadband_deg_s', DEFAULT_YAW_RATE_DEADBAND_DEG_S)
        guard = OffboardYawDamping(self.cf, path,
            deadband_deg_s=deadband if enabled and not recover_only else 0.)
        if enabled or path.exists():
            if (getattr(self, 'flying', False) or getattr(self.args, 'skip_takeoff', False)
                    or getattr(self.args, 'skip_landing', False)):
                raise ValueError('yaw damping setup/recovery requires grounded startup and normal landing')
            # Recover an interrupted previous run before applying any new mode.
            guard.restore()
        self.cf._offboard_yaw_damping_active = False
        if not enabled or recover_only:
            return
        if (self.args.controller_type != 'pid' or getattr(self.args, 'calibrate', False)
                or not getattr(self.args, 'interaction', False)):
            raise ValueError('yaw_rate_damping requires a PID interaction run, not calibration')
        self._offboard_yaw_damping = guard
        guard.prepare()
        self.cf._offboard_yaw_damping_guard = guard
        self.log_manager.add_log_entry('configs', {
            'enabled': True,
            'original_yaw_angle_gains': {k: guard.original[k] for k in YAW_ANGLE_GAINS},
            'original_yaw_rate_gains': {k: guard.original[k] for k in YAW_RATE_GAINS if k in guard.original},
            'yaw_angle_gains': dict.fromkeys(YAW_ANGLE_GAINS, 0.0),
            'yaw_rate_deadband_deg_s': guard.deadband_deg_s,
            'yaw_rate_pid': 'threshold_gated_p_only' if guard.deadband_deg_s else 'unchanged',
            'activation': 'stable_interaction_ready',
        }, name='Offboard Yaw Rate Damping')

    def _prepare_offboard_position_control(self, *, recover_only=False):
        from pathlib import Path
        import hashlib
        from Interaction.position_follow import PositionFollowPidContext
        from Interaction.level_coast import resolve_command_modes
        from Interaction.position_handoff import handoff_enabled
        translation = (self.mission or {}).get('Interaction', {}).get('config', {})
        modes = (resolve_command_modes(translation.get('level_coast') or {})
                 if translation.get('behavior') == 'level_coast' else {})
        # Calibration uses the ordinary position PID even when the mission's
        # later interaction policy follows position. Still recover persisted
        # gains from an interrupted interaction before configuring calibration.
        enabled = (('position' in modes.values() or handoff_enabled(translation))
                   and not getattr(self.args, 'calibrate', False))
        identity = getattr(self.args, 'drone_id', None)
        if identity is None:
            if enabled:
                raise ValueError('position-follow requires drone_id for parameter recovery')
            return
        key = hashlib.sha256(str(identity).encode()).hexdigest()[:16]
        path = Path(__file__).resolve().parent / 'cache' / f'position-follow-gains-{key}.json'
        guard = PositionFollowPidContext(self.cf, path)
        if enabled or path.exists():
            if (getattr(self, 'flying', False) or getattr(self.args, 'skip_takeoff', False)
                    or getattr(self.args, 'skip_landing', False)):
                raise ValueError('position-follow setup/recovery requires grounded startup and normal landing')
            guard.restore()
        if not enabled or recover_only:
            return
        if (self.args.controller_type != 'pid' or getattr(self.args, 'calibrate', False)
                or not getattr(self.args, 'interaction', False)):
            raise ValueError('position-follow requires a PID interaction run')
        # Store before prepare so partial parameter writes are also recovered.
        self._offboard_position_pid = guard
        guard.prepare()
        self.cf._offboard_position_pid = guard
        self.log_manager.add_log_entry('configs', {
            **modes, 'confirmed_pid_parameters': guard.parameters,
            'xy_control': 'P-only position and velocity; ordinary Z and attitude/rate PID',
        }, name='Offboard Position Follow PID')

    def setup_params(self):
        logger.info("Setting up parameters...")

        self._prepare_offboard_yaw_damping(recover_only=True)
        self._prepare_offboard_position_control(recover_only=True)

        self._activate_kalman_estimator()
        if not getattr(self.args, 'crazysim', False):
            self._activate_tumble_check()
        if (self.args.vicon or (self.args.tracker
                and not getattr(self.args, "save_tracker", False))):
            self._set_position_sensitivity(self._external_position_std_dev())
        if self.args.vicon:
            self._set_orientation_sensitivity(self.cfg.ORIENTATION_STD_DEV)
        if self.args.controller_type == "pid":
            self._activate_pid_controller()
        elif self.args.controller_type == "mellinger":
            self._activate_mellinger_controller()
        else:
            self._activate_pid_controller()
        self._activate_high_level_commander()
        if (getattr(self, '_guarded_waypoint', None) is not None and
                'pRelAuto' in self.cf.param.toc.toc.get('hlCommander', {})):
            from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
            self.cf.param.set_value('hlCommander.pRelAuto', '0')
            confirm_firmware_mode_parameters(self.cf.param, expected={'hlCommander.pRelAuto': 0})
        if self.use_flowdeck:
            self._set_pid_values(self.cfg.PID_VALUES_FLOWDECK)
        else:
            self._set_pid_values(self.cfg.PID_VALUES)

        if (getattr(self.args, 'calibrate', False)
                and not getattr(self.args, 'planar_braking_calibration', False)
                and not getattr(self.args, 'imu_validation_session', None)
                and self.args.controller_type == 'pid'):
            from Interaction.firmware_response_model import confirm_pid_context
            configured = self.cfg.PID_VALUES_FLOWDECK if self.use_flowdeck else self.cfg.PID_VALUES
            self._response_calibration_pid = confirm_pid_context(self.cf.param, configured)
            self.log_manager.add_log_entry('events', {
                'time': time.time(), 'pid_values': self._response_calibration_pid,
            }, name='Attitude Response Calibration Context')

        if (self.args.vicon or self.use_flowdeck or getattr(self.args, 'crazysim', False)) and (not self.args.ground_test) and not (self.args.skip_landing and self.args.skip_takeoff):
            self._set_initial_position(self.init_coord[0], self.init_coord[1], self.init_coord[2], self.args.init_yaw)
            reset_estimator(self.cf)
        if getattr(self.args, 'crazysim', False):
            # estimatorKalmanInit() deliberately clears this experiment gate.
            # Arm it only after the reset so contact-to-release propagation is
            # available to offboard braking. The optional PID mode changes
            # only the roll/pitch estimate consumed by the existing attitude
            # PID; position, velocity, yaw and the PID law stay unchanged.
            # Authority is opened only by the confirmed contact transition and
            # closed in the exact profile-completion/handoff cycle.
            self.cf.param.set_value('kalmanPRel.controlRp', '0')
            self.cf.param.set_value('kalmanPRel.enable', '1')
            self.cf.param.set_value(
                'hlCommander.pRelVel',
                '0',
            )
        if getattr(self, 'firmware_auto_brake_enabled', False):
            self._setup_firmware_auto_brake_params()
            translation = (self.mission or {}).get('Interaction', {}).get('config', {})
            if (translation.get('behavior') == 'level_coast'
                    and (translation.get('level_coast') or {}).get('coast_command_mode') == 'scurve'):
                from Interaction.level_coast_scurve import ContactEstimatorSelector
                selector = ContactEstimatorSelector(self.cf, switching_enabled=(
                    (translation.get('level_coast') or {}).get('estimator_switch_at', 'release') != 'never'))
                selector.prepare()
                self.cf._level_coast_estimator_selector = selector
        else:
            self._setup_firmware_pid_reset_params()

        translation = (self.mission or {}).get('Interaction', {}).get('config', {})
        if translation.get('behavior') == 'level_coast':
            from Interaction.direct_pwm_replay import configuration as pwm_replay_configuration, prepare as prepare_pwm_replay
            from Interaction.push_force_rendering import configuration, prepare
            push_force = configuration(translation.get('level_coast') or {})
            pwm_replay = pwm_replay_configuration(translation, push_force)
            if push_force is not None:
                if self.args.controller_type != 'pid':
                    raise ValueError('FC push rendering requires the PID controller')
                prepare(self.cf, push_force)
            if pwm_replay is not None:
                prepare_pwm_replay(self.cf, pwm_replay)

        self._prepare_offboard_yaw_damping()
        self._prepare_offboard_position_control()

        from Interaction.estimator_ram_trace import prepare_interaction_recorder
        prepare_interaction_recorder(self)
        from Interaction.estimator_hover_live import requested, LiveHoverXY
        if requested(getattr(self, 'mission', None)):
            self._estimator_hover_xy = LiveHoverXY(self)

    def arm(self):
        if self.args.ground_test or self.args.skip_arm:
            return

        if getattr(self, '_fc_kid_active', False):
            from Interaction.fc_kid_active import preflight
            preflight(self)
        if getattr(self, '_translation_admittance', None) is not None:
            from Interaction.translation_admittance import TranslationAdmittance
            # Move a full collection ahead of the final pre-arm checks so
            # telemetry can refresh during board verification. Keep auto GC on.
            started = time.monotonic()
            collected = gc.collect(2)
            elapsed_ms = (time.monotonic() - started) * 1000
            logger.info("LB12 pre-arm GC2 took %.1f ms, collected %d objects",
                        elapsed_ms, collected)
            self.log_manager.add_log_entry("events", {
                "time": time.time(), "duration_ms": elapsed_ms, "collected": collected,
            }, name="Pre-arm GC2")
            admittance = TranslationAdmittance(self.cf, self.log_manager, self._translation_admittance)
            admittance.prepare()
            self.cf._translation_admittance = admittance
        self.verify_firmware_pid_reset_ready()
        self.verify_contact_attitude_final_prearm_ready()
        position_pid = getattr(self, '_offboard_position_pid', None)
        if position_pid is not None:
            position_pid.verify()
        if (getattr(self, 'firmware_auto_brake_enabled', False) and
                (self.firmware_auto_brake_mode == 'pi_joint'
                 or getattr(self, '_firmware_response_expected', None) is not None)):
            # The orchestrator handshake may take time after setup_params.
            # Refuse arming if the prewarmed worker died while waiting.
            self.verify_firmware_auto_brake_ready()
        logger.info("Arming...")
        self.cf.platform.send_arming_request(True)
        time.sleep(1.0)
        self.log_manager.add_log_entry("events", {"time": time.time(), "name": "armed"})

    def run_mission(self):
        if getattr(self, '_imu_validation_capture', None) is not None:
            self._imu_validation_capture.run()
        elif self.args.autotune:
            autotuner = PIDAutotuner(self)
            autotuner.run_autotune()
        elif self.args.simple_takeoff:
            self.hover()
        elif self.args.rotation_test:
            self.test_rotation_limit()
        elif self.args.xy_tune:
            self.xy_tune_pattern()
        elif self.args.z_tune:
            self.z_tune_pattern()
        elif self.args.trajectory:
            self.fly_trajectory(self.args.trajectory)
        elif getattr(self.args, 'hover', False):
            self.run_hover_forever()
        elif getattr(self.args, 'baseline', False):
            self.run_baseline()
        elif (getattr(self.args, 'calibrate', False)
              or getattr(self.args, 'braking_test', False)
              or getattr(self.args, 'mpc', False)):
            self.calibration_switch()
        elif self.args.orchestrated:
            if self.args.illumination:
                self.run_multiple_orchestrated_missions()
            elif self.args.interaction or self.args.sense:
                self.interation_switch()

        else:
            logger.info(f"Hovering for {self.args.t} seconds...")
            self._safe_sleep(self.args.t)

    def hover(self, hover_time=None):
        if hover_time is None:
            hover_time = self.args.t
        self.hl_commander.go_to(0.0, 0.0, self.args.takeoff_altitude, self.args.init_yaw, hover_time, relative=False)
        self._safe_sleep(hover_time)

    def run_hover_forever(self):
        """Move to world (0, 0, 1) and hold there until externally stopped."""
        target = (0.0, 0.0, 1.0)
        yaw_deg = 0.0
        travel_duration_s = 2.0
        logger.info(
            "Hover mode: moving to (%.2f, %.2f, %.2f)m, then holding until stopped.",
            *target,
        )
        if self.log_manager is not None:
            self.log_manager.add_log_entry(
                'events',
                {
                    'time': time.time(),
                    'target_position_m': list(target),
                    'yaw_deg': yaw_deg,
                    'travel_duration_s': travel_duration_s,
                },
                name='Hover Target Commanded',
            )
        self.hl_commander.go_to(
            *target, yaw_deg, travel_duration_s, relative=False
        )
        self._safe_sleep(travel_duration_s)
        logger.info("Hover mode: holding at (0.00, 0.00, 1.00)m.")
        while True:
            # The high-level commander holds the completed trajectory endpoint.
            # Sleeping through the normal safety wrapper keeps battery and
            # orchestrator STOP/LAND handling active without changing ownership.
            self._safe_sleep(1.0)

    def run_baseline(self):
        """Compare an HLC outbound leg with an LL position-command return."""
        start_position = (0.0, -1.0, 1.0)
        outbound_position = (0.0, 1.0, 1.0)
        yaw_deg = 0.0
        outbound_duration_s = 2.0
        destination_hold_s = 5.0
        return_command_duration_s = 3.0
        command_rate_hz = 100.0

        def log_event(name, **data):
            if self.log_manager is not None:
                self.log_manager.add_log_entry(
                    'events', {'time': time.time(), **data}, name=name,
                )

        logger.info(
            'Baseline outbound: HLC go_to %s -> %s over %.1fs',
            start_position, outbound_position, outbound_duration_s,
        )
        log_event(
            'Baseline High Level Outbound Started',
            start_position_m=list(start_position),
            target_position_m=list(outbound_position),
            duration_s=outbound_duration_s,
            command_owner='high_level_commander',
        )
        self.hl_commander.go_to(
            *outbound_position, yaw_deg, outbound_duration_s,
            relative=False,
        )
        self._safe_sleep(outbound_duration_s)

        log_event(
            'Baseline Destination Hold Started',
            target_position_m=list(outbound_position),
            duration_s=destination_hold_s,
            command_owner='high_level_commander',
        )
        self._safe_sleep(destination_hold_s)

        reset_started_at = time.time()
        reset_method = reset_pid_integrators_without_ack(
            self.cf, ('posCtlPid.resetI', 'velCtlPid.resetI'),
        )
        reset_elapsed_s = time.time() - reset_started_at
        log_event(
            'Baseline Position Return Started',
            start_position_m=list(outbound_position),
            target_position_m=list(start_position),
            command_owner='low_level_position_setpoint',
            command_rate_hz=command_rate_hz,
            command_duration_s=return_command_duration_s,
            position_integrators_reset=True,
            integrator_reset_method=reset_method,
            integrator_reset_elapsed_s=reset_elapsed_s,
        )
        logger.info(
            'Baseline return: streaming position target %s at %.0fHz for %.1fs',
            start_position, command_rate_hz, return_command_duration_s,
        )
        command_period_s = 1.0 / command_rate_hz
        command_count = int(round(
            return_command_duration_s * command_rate_hz
        ))
        for _ in range(command_count):
            self.ll_commander.send_position_setpoint(
                *start_position, yaw_deg,
            )
            self._safe_sleep(command_period_s)

        log_event(
            'Baseline Complete',
            final_target_position_m=list(start_position),
            position_command_count=command_count,
        )

    def xy_tune_pattern(self):
        logger.info("Executing XY Tune Pattern...")
        flight_time = 2
        self.hl_commander.go_to(0, 0, 1, 0, flight_time, relative=False)
        self._safe_sleep(flight_time)

        for _ in range(3):
            self.hl_commander.go_to(1.5, 0, 1, 0, flight_time, relative=False)
            self._safe_sleep(flight_time)

            self.hl_commander.go_to(0, 0, 1, 0, flight_time, relative=False)
            self._safe_sleep(flight_time)

        for _ in range(3):
            self.hl_commander.go_to(0, 1.5, 1, 0, flight_time, relative=False)
            self._safe_sleep(flight_time)

            self.hl_commander.go_to(0, 0, 1, 0, flight_time, relative=False)
            self._safe_sleep(flight_time)

    def z_tune_pattern(self):
        logger.info("Executing Z Tune Pattern...")

        flight_time = 1.5
        self.hl_commander.go_to(0, 0, 0.5, 0, flight_time, relative=False)
        self._safe_sleep(flight_time)

        for _ in range(3):
            self.hl_commander.go_to(0, 0, 1.5, 0, flight_time, relative=False)
            self._safe_sleep(flight_time)
            self.hl_commander.go_to(0, 0, 0.5, 0, flight_time, relative=False)
            self._safe_sleep(flight_time)

    def fly_trajectory(self, file_path):
        logger.info(f"Executing Trajectory from {file_path}...")
        trajectory, fps = create_trajectory_from_file(file_path, self.args.takeoff_altitude)

        for p in trajectory:
            self.hl_commander.go_to(*p, 0, 1 / fps)
            self._safe_sleep(1 / fps)

    def _compute_viewpoint_transform(self, mission):
        """Return the preflight RGB-camera correction, or ``None``.

        New orchestrators pass the measured camera delta directly.  The
        legacy ``--viewpoint`` form remains supported and is converted to the
        same actual-minus-authored delta here.
        """
        camera = mission.get('camera')
        explicit_offset = getattr(self.args, 'viewpoint_offset', None)
        actual_viewpoint = getattr(self.args, 'viewpoint', None)
        yaw_offset = wrap_radians(
            getattr(self.args, 'viewpoint_yaw_offset', 0.0) or 0.0
        )

        if explicit_offset is None and actual_viewpoint is None:
            return None
        if not camera or len(camera) < 3:
            logger.warning(
                "Ignoring camera viewpoint correction because the mission "
                "does not define camera: [x, y, z]"
            )
            return None

        if explicit_offset is not None:
            position_offset = [float(value) for value in explicit_offset]
            actual = [camera[index] + position_offset[index] for index in range(3)]
            source = "preflight RGB PnP"
        else:
            actual = [float(value) for value in actual_viewpoint]
            position_offset = [
                actual[index] - float(camera[index]) for index in range(3)
            ]
            source = "legacy viewpoint"

        translation = affine_translation(
            camera,
            position_offset,
            yaw_offset,
        )
        logger.info(f"Camera correction source: {source}")
        logger.info(f"Authored camera position: {camera}")
        logger.info(f"Actual camera position: {actual}")
        logger.info(f"Camera position offset: {position_offset}")
        logger.info(
            "Camera yaw offset: %.6f rad (%.3f deg)",
            yaw_offset,
            math.degrees(yaw_offset),
        )
        logger.info(
            "Reference affine translation (zero authored yaw): %s",
            translation,
        )
        return {
            'camera': [float(value) for value in camera[:3]],
            'position_offset': position_offset,
            'yaw_offset_rad': yaw_offset,
            'affine_translation': translation,
        }

    def _compute_viewpoint_offset(self, mission):
        """Compatibility accessor for logging the affine translation term."""
        transform = self._compute_viewpoint_transform(mission)
        if transform is None:
            return [0.0, 0.0, 0.0]
        return transform['affine_translation']

    def _apply_viewpoint_transform(
            self, mission, target, waypoints, position_offset=None):
        """Apply one camera-frame correction to authored mission points.

        SFL yaw values are unwrapped radians.  Legacy per-drone
        ``position_offset`` values remain world-axis corrections and are
        returned for the caller to add after this global camera transform.
        Authored positions already account for the lighting-module mount.
        """
        transform = self._compute_viewpoint_transform(mission)
        base_offset = list(position_offset or [0.0, 0.0, 0.0])
        if transform is None:
            return None, base_offset

        camera = transform['camera']
        camera_offset = transform['position_offset']
        camera_yaw = transform['yaw_offset_rad']
        for point in [target, *waypoints]:
            authored_yaw = float(point[3]) if len(point) > 3 else 0.0
            final_yaw = transform_yaw_rad(authored_yaw, camera_yaw)
            point[:3] = transform_position(
                point[:3],
                camera,
                camera_offset,
                camera_yaw,
            )
            if len(point) == 3:
                point.append(final_yaw)
            else:
                point[3] = final_yaw

        return transform, base_offset

    def _compute_reference_offset(self, mission):
        if not getattr(self.args, 'reference', None):
            return [0.0, 0.0, 0.0]
            
        reference = mission.get('reference', None)
        if not reference:
            return [0.0, 0.0, 0.0]

            
        ref_offset = [
            self.args.reference[0] - reference[0],
            self.args.reference[1] - reference[1],
            self.args.reference[2] - reference[2]
        ]

        logger.info(f"GT Reference: {reference}")
        logger.info(f"ACT Reference: {self.args.reference}")
        logger.info(f"Reference offset: {ref_offset}")

        return ref_offset

    def orchestrated_mission_interaction(self):
        mission_setting = self.mission['drones'][self.args.drone_id]
        # YAML anchors can alias the target and waypoint rows. Give every
        # execution point its own list before applying in-place corrections.
        target = list(mission_setting['target'])
        waypoints = [list(point) for point in mission_setting.get('waypoints', [])]
        position_offset = mission_setting.get('position_offset', None)
        low_level_setpoint = mission_setting.get('low_level_setpoint', [])
        rotation_test = mission_setting.get('rotation_test', [])
        follow = mission_setting.get('follow', False)
        params = mission_setting.get('params', {'linear': False, 'relative': False})
        angles = mission_setting.get('servos', [])
        pointers = mission_setting.get('pointers', [])
        delta_t = mission_setting['delta_t']
        led_color = mission_setting.get('color')
        led_setting = mission_setting.get('led', {})
        interaction_mode = mission_setting.get('interaction', None)
        execution = False if self.args.droneless else True

        viewpoint_transform, base_offset = self._apply_viewpoint_transform(
            self.mission,
            target,
            waypoints,
            position_offset,
        )
        self.viewpoint_offsets.append(
            viewpoint_transform['affine_translation']
            if viewpoint_transform is not None
            else [0.0, 0.0, 0.0]
        )
        if any(abs(value) > 1e-6 for value in base_offset):
            for i in range(3):
                target[i] += base_offset[i]
            for j in range(len(waypoints)):
                for i in range(3):
                    waypoints[j][i] += base_offset[i]

        if len(target) == 3:
            target.append(0.0)
        if len(target) == 4:
            target.append(0.0)
        x, y, z, yaw, _ = target

        dt = 3
        if self.init_coord:
            xi, yi, _ = self.init_coord
            dist = ((xi - x) ** 2 + (yi - y) ** 2) ** 0.5
            dt = 6 * dist

        if len(angles):
            self.smooth_controller.set_group_values("servos", angles[0], duration=1.0)

        if not self.args.ground_test:
            self.hl_commander.go_to(x, y, z, yaw, dt, relative=False)
            self._safe_sleep(dt + 1)

        if self.manifest['mission']['require_handshake']:
            self.handshake()

        self.animation_start_times.append(time.time())
        if hasattr(self, 'animation_clock_samples'):
            self.animation_clock_samples.append(dict(phase='start',
                mission_index=len(self.animation_start_times)-1,
                animation_epoch_s=self.animation_start_times[-1], **clock_sample()))

        if len(pointers):
            self.smooth_controller.register_group(
                name="pointers",
                initial_values=pointers[0],
                callback=lambda vals: self.update_led(vals, led_setting),
                always_callback=True
            )
        elif led_setting.get('mode') == 'expression':
            def update_led_cb():
                self.update_led(pointers, led_setting)
            self._led_update_callback = update_led_cb
            self.smooth_controller.add_update_callback(update_led_cb)
        elif led_color is not None:
            self.led.show_single_color(led_color)

        if interaction_mode == 'peer':
            port = self.manifest['controller'].get('zmq_interact_port', 5560)
            peer_ips = [d['ip'] for d in self.manifest['drones'] if d['id'] != self.args.drone_id]
            peer_transport = self.mission.get('Interaction', {}).get('peer_transport', 'udp').lower()
            if peer_transport == 'tcp':
                from Interaction.ConnectionHelper import TCPPeerPublisher, TCPPeerSubscriber
                latency_test = self.mission.get('Interaction', {}).get('action') == 'peer_latency_test'
                interact_pub = TCPPeerPublisher(port, unlimited_hwm=latency_test)
                interact_sub = TCPPeerSubscriber(peer_ips, port, unlimited_hwm=latency_test)
                logger.info(f"Peer mode: TCP/ZMQ bound on :{port}, peers={peer_ips}")
            else:
                from Interaction.ConnectionHelper import UDPPublisher, UDPSubscriber
                interact_pub = UDPPublisher(peer_ips, port)
                interact_sub = UDPSubscriber(port)
                logger.info(f"Peer mode: UDP bound on :{port}, peers={peer_ips}")
            time.sleep(0.2)
            IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
                                     self.args.smooth_controller_rate, drone_id=self.args.drone_id,
                                     pub_socket=interact_pub, sub_socket=interact_sub, execute=execution, set_color=self.led.show_single_color,
                                     orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                                     force_sensor=self.force_sensor,
                                     sense_axis=self.args.sense_axis,
                                     sense_sign=self.args.sense_sign,
                                     sense_max_age_s=self.args.sense_max_age)
            IC.run()
            interact_pub.close()
            interact_sub.close()

        elif follow:
            leader_id = follow['id']
            leader_drone = self._get_drone_by_id(leader_id)
            if leader_drone:
                logger.info(f"following {leader_id}")
            
                if self.args.vicon_mode == "rigidbody":
                    leader_obj_name = leader_drone['obj_name']
                    self.mocap.subscribe_object(leader_obj_name,
                                                lambda frame: self._follow_with_offset(frame, follow['offset']))
                    self._safe_sleep(delta_t)
                    self.mocap.unsubscribe_object(leader_obj_name)
                elif self.args.vicon_mode == "pointcloud":
                    leader_target_pos = self.mission['drones'][leader_id]['target'][:3]
                    self.mocap.subscribe_point(leader_target_pos,
                                               lambda frame: self._follow_with_offset(frame, follow['offset']),
                                               name=leader_id)
                    self._safe_sleep(delta_t)
                    self.mocap.unsubscribe_point(leader_id)
                self.ll_commander.send_notify_setpoint_stop()
            leader_id = follow['id']
            leader_drone = self._get_drone_by_id(leader_id)

            if leader_drone:
                logger.info(f"following {leader_id}")
                self.log_manager.add_log_group(follow['id'], kf=True)
            if self.args.vicon_mode == "rigidbody":
                self.mocap.subscribe_object(follow['id'],
                                            lambda frame: self._log_mocap(frame, follow['id']))
            elif self.args.vicon_mode == "pointcloud":
                leader_target_pos = self.mission['drones'][follow['id']]['target'][:3]
                self.mocap.subscribe_point(leader_target_pos,
                                               lambda frame: self._log_mocap(frame, follow['id']),
                                               name=follow['id'])

            IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
                                     self.args.smooth_controller_rate, drone_id=self.args.drone_id, leader_info=follow, execute=execution,
                                     orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                                     force_sensor=self.force_sensor,
                                     sense_axis=self.args.sense_axis,
                                     sense_sign=self.args.sense_sign,
                                     sense_max_age_s=self.args.sense_max_age)
            IC.run()
            self.mocap.unsubscribe_point(leader_id)
            self.ll_commander.send_notify_setpoint_stop()

        elif interaction_mode == 'single':
            # Find drones that are passive (no 'interaction' and no 'follow' in their
            # mission config) — these become the I-LBs that receive commands from this drone.
            drone_mission = self.mission.get('drones', {})
            passive_ips = [
                d['ip'] for d in self.manifest['drones']
                if d['id'] != self.args.drone_id
                and drone_mission.get(d['id'], {}).get('interaction', None) == 'avoid'
            ]

            interact_pub = None
            interact_sub = None
            if passive_ips:
                port = self.manifest['controller'].get('zmq_interact_port', 5560)
                peer_transport = self.mission.get('Interaction', {}).get('peer_transport', 'tcp').lower()
                if peer_transport == 'tcp':
                    from Interaction.ConnectionHelper import TCPPeerPublisher, TCPPeerSubscriber
                    interact_pub = TCPPeerPublisher(port)
                    interact_sub = TCPPeerSubscriber(passive_ips, port)
                    logger.info(f"Interaction single: TCP on :{port}, I-LBs={passive_ips}")
                else:
                    from Interaction.ConnectionHelper import UDPPublisher, UDPSubscriber
                    interact_pub = UDPPublisher(passive_ips, port)
                    interact_sub = UDPSubscriber(port)
                    logger.info(f"Interaction single: UDP on :{port}, I-LBs={passive_ips}")
                time.sleep(0.5)  # allow I-LB subscribers to connect before first publish

            IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
                                     self.args.smooth_controller_rate, drone_id=self.args.drone_id,
                                     pub_socket=interact_pub, sub_socket=interact_sub, set_color=self.led.show_single_color,
                                     execute=execution, orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                                     force_sensor=self.force_sensor,
                                     sense_axis=self.args.sense_axis,
                                     sense_sign=self.args.sense_sign,
                                     sense_max_age_s=self.args.sense_max_age)
            IC.run()
            if interact_pub is not None:
                interact_pub.close()
            if interact_sub is not None:
                interact_sub.close()

        elif interaction_mode == 'avoid':
            # Passive I-LB: connect back to the UI-LB (interaction: single drone),
            # publish own position, and execute APF commands sent by the UI-LB.
            drone_mission = self.mission.get('drones', {})
            ui_lb_drone = next(
                (d for d in self.manifest['drones']
                 if drone_mission.get(d['id'], {}).get('interaction') == 'single'),
                None
            )
            interact_pub = None
            interact_sub = None
            if ui_lb_drone is not None:
                ui_lb_ip = ui_lb_drone['ip']
                port = self.manifest['controller'].get('zmq_interact_port', 5560)
                peer_transport = self.mission.get('Interaction', {}).get('peer_transport', 'tcp').lower()
                if peer_transport == 'tcp':
                    from Interaction.ConnectionHelper import TCPPeerPublisher, TCPPeerSubscriber
                    interact_pub = TCPPeerPublisher(port)
                    interact_sub = TCPPeerSubscriber([ui_lb_ip], port)
                    logger.info(f"Passive avoid: TCP on :{port}, UI-LB={ui_lb_ip}")
                else:
                    from Interaction.ConnectionHelper import UDPPublisher, UDPSubscriber
                    interact_pub = UDPPublisher([ui_lb_ip], port)
                    interact_sub = UDPSubscriber(port)
                    logger.info(f"Passive avoid: UDP on :{port}, UI-LB={ui_lb_ip}")
                time.sleep(0.5)

            IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
                                     self.args.smooth_controller_rate,
                                     drone_id=self.args.drone_id,
                                     pub_socket=interact_pub, sub_socket=interact_sub,
                                     execute=execution, orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                                     force_sensor=self.force_sensor,
                                     sense_axis=self.args.sense_axis,
                                     sense_sign=self.args.sense_sign,
                                     sense_max_age_s=self.args.sense_max_age)
            IC.run_passive_avoidance()
            if interact_pub is not None:
                interact_pub.close()
            if interact_sub is not None:
                interact_sub.close()

        self.animation_stop_times.append(time.time())
        if hasattr(self, 'animation_clock_samples'):
            self.animation_clock_samples.append(dict(phase='stop',
                mission_index=len(self.animation_stop_times)-1,
                animation_epoch_s=self.animation_stop_times[-1], **clock_sample()))

        if not len(pointers) and led_setting.get('mode') == 'expression':
            self.smooth_controller.remove_update_callback(update_led_cb)
            self._led_update_callback = None

        self.led.clear()

    def interation_switch(self):

        # IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
        #                          self.args.smooth_controller_rate, drone_id=self.args.drone_id, leader_info=None,
        #                          orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None)
        # IC.run_unit_test()
        # return
        try:
            if self.args.ground_test:
                self._safe_sleep(30)
                return

            waypoint = getattr(self, '_guarded_waypoint', None)
            if waypoint is not None:
                waypoint.run(self.hl_commander.go_to, self._safe_sleep, self.args.init_yaw,
                             self.log_manager.add_log_entry, self.push_socket.send_json)
            elif getattr(self, '_fc_kid_active', False):
                logger.info('LB12 FC KID: holding a fixed position for a single contact.')
                self.run_multiple_orchestrated_missions()
            elif self.mission.get('Interaction', {}).get('config', {}).get('behavior') == 'prev':
                logger.info('Prev behavior: running SFL position hold without interaction detection.')
                self.run_multiple_orchestrated_missions()
            elif self.args.intractable_illumination:
                self.orchestrated_mission_interaction()
            elif self.mission.get("Recap", None):
                recap_cfg = self.mission["Recap"]
                n = recap_cfg.get("iterations", 1)

                # Support both single file (legacy) and list of files.
                raw_files = recap_cfg.get("files", recap_cfg.get("file"))
                if isinstance(raw_files, str):
                    files = [raw_files]
                else:
                    files = list(raw_files)

                logger.info(f"Recap mode: {n} iteration(s) x {len(files)} file(s)")
                first_run = True
                for i in range(n):
                    for j, file_path in enumerate(files):
                        logger.info(f"--- Recap iteration {i + 1}/{n}, file {j + 1}/{len(files)}: {file_path} ---")

                        # Skip takeoff only on the very first run (already airborne).
                        if not first_run:
                            self._recap_land()
                            self._recap_takeoff()
                        first_run = False

                        # Build a per-file mission dict so IC sees the right file + alpha_vel.
                        IC = InteractionsControl(
                            self.cf, self._safe_sleep,
                            self.log_manager, self.mission,
                            self.args.smooth_controller_rate, drone_id=self.args.drone_id,
                            orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                            force_sensor=self.force_sensor,
                            sense_axis=self.args.sense_axis,
                            sense_sign=self.args.sense_sign,
                            sense_max_age_s=self.args.sense_max_age,
                        )
                        IC.run_recap(file_path)
            elif self.mission.get('Interaction', {}).get('action') == 'peer_latency_test':
                port = self.manifest['controller'].get('zmq_interact_port', 5560)
                peer_ips = [d['ip'] for d in self.manifest['drones'] if d['id'] != self.args.drone_id]
                from Interaction.ConnectionHelper import TCPPeerPublisher, TCPPeerSubscriber
                interact_pub = TCPPeerPublisher(port, unlimited_hwm=True)
                interact_sub = TCPPeerSubscriber(peer_ips, port, unlimited_hwm=True)
                logger.info(f"Peer latency test: TCP bound on :{port}, peers={peer_ips}")
                time.sleep(0.2)
                IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
                                         self.args.smooth_controller_rate, drone_id=self.args.drone_id,
                                         pub_socket=interact_pub, sub_socket=interact_sub,
                                         orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                                         force_sensor=self.force_sensor,
                                         sense_axis=self.args.sense_axis,
                                         sense_sign=self.args.sense_sign,
                                         sense_max_age_s=self.args.sense_max_age)
                IC.run()
                interact_pub.close()
                interact_sub.close()

            else:
                n = self.mission["Interaction"].get("iteration", 1)
                logger.info(f"Iteration {n}")
                first_run = True
                for i in range(n):

                    if not first_run:
                        self._recap_land()
                        self._recap_takeoff()
                    first_run = False
                    mission_setting = self.mission['drones'][self.args.drone_id]
                    follow = mission_setting.get('follow', None)
                    if follow:
                        self.log_manager.add_log_group(follow['id'], kf=True)
                        if self.args.vicon_mode == "rigidbody":
                            self.mocap.subscribe_object(follow['id'],
                                                        lambda frame: self._log_mocap(frame, follow['id']))
                        elif self.args.vicon_mode == "pointcloud":
                            leader_target_pos = self.mission['drones'][follow['id']]['target'][:3]
                            self.mocap.subscribe_point(leader_target_pos,
                                                       lambda frame: self._log_mocap(frame, follow['id']),
                                                       name=follow['id'])

                    IC = InteractionsControl(self.cf, self._safe_sleep, self.log_manager, self.mission,
                                             self.args.smooth_controller_rate, drone_id=self.args.drone_id, leader_info=follow,
                                             orchestrator_ip=self.manifest['controller']['ip'] if self.manifest else None,
                                             force_sensor=self.force_sensor,
                                             sense_axis=self.args.sense_axis,
                                             sense_sign=self.args.sense_sign,
                                             sense_max_age_s=self.args.sense_max_age,
                                             contact_attitude_shadow=(
                                                 self.contact_attitude_shadow
                                             ),
                                             pid_attitude_source=(
                                                 self.args.pid_attitude_source
                                             ))
                    try:
                        IC.run()
                    finally:
                        self._interaction_high_level_active = bool(
                            getattr(IC, '_translation_high_level_active', False)
                        )

        except Exception as e:
            logging.error(f"Interaction Error: {e}\n")
            if (getattr(self, 'firmware_auto_brake_enabled', False) or
                    getattr(self, '_fc_kid_active', False) or
                    getattr(self, '_guarded_waypoint', None) is not None or
                    (self.mission or {}).get('Interaction', {}).get('config', {}).get('behavior') in ('level_coast', 'prev') or
                    getattr(self.args, 'contact_attitude_run', None) is not None):
                raise
        finally:
            if (
                getattr(self.args, 'crazysim', False)
                and self.args.pid_attitude_source
                == 'post-release-15state'
            ):
                self.cf.param.set_value('kalmanPRel.controlRp', '0')
            if (getattr(self, '_guarded_waypoint', None) is None
                    and not getattr(self, 'firmware_auto_brake_enabled', False)):
                self.ll_commander.send_notify_setpoint_stop()

    def calibration_switch(self):
        """Run one isolated calibration/data-collection flight mode."""
        try:
            targeted_braking = bool(getattr(
                self.args, 'targeted_braking_calibration', False
            ))
            planar_braking = bool(getattr(
                self.args, 'planar_braking_calibration', False
            ))
            if targeted_braking and (
                    not getattr(self.args, 'calibrate', False)
                    or getattr(self.args, 'braking_test', False)
                    or getattr(self.args, 'interaction', False)
                    or getattr(self.args, 'mpc', False)
                    or getattr(self.args, 'ground_test', False)):
                raise ValueError(
                    '--targeted-braking-calibration requires --calibrate '
                    'without --interaction, --braking-test, or --ground-test'
                )
            adaptive_selection = getattr(
                self.args, 'adaptive_braking_calibration', None
            )
            adaptive_braking = (
                False
                if adaptive_selection is None
                else bool(adaptive_selection)
            )
            if adaptive_braking and (
                    not getattr(self.args, 'calibrate', False)
                    or getattr(self.args, 'braking_test', False)
                    or getattr(self.args, 'interaction', False)
                    or getattr(self.args, 'mpc', False)):
                raise ValueError(
                    '--adaptive-braking-calibration requires --calibrate '
                    'without --interaction or --braking-test'
                )
            if planar_braking and (not self.args.calibrate or targeted_braking
                                   or adaptive_braking or self.args.ground_test):
                raise ValueError(
                    '--planar-braking-calibration requires isolated --calibrate '
                    'without targeted/adaptive braking or ground-test'
                )
            if self.args.ground_test:
                self._safe_sleep(1)
                return
            calibration_mission = self.mission
            if getattr(self.args, 'mpc', False):
                from Interaction.mpc_bootstrap_calibration import (
                    configure_mpc_bootstrap_mission,
                )
                calibration_mission = configure_mpc_bootstrap_mission(
                    self.mission
                )
            elif getattr(self.args, 'calibrate', False):
                # Plain calibration contains only contact-free wrench/XYZ
                # excitation. Planar braking is an explicit opt-in, and every
                # override stays scoped to an independent mission copy.
                calibration_mission = deepcopy(self.mission)
                wrench_config = calibration_mission.setdefault('Interaction', {}).setdefault(
                    'config', {}).setdefault('wrench_interaction', {})
                if 'firmware_auto_brake' in wrench_config:
                    wrench_config['firmware_auto_brake']['enabled'] = False
                wrench_config.setdefault('adaptive_braking_calibration', {})[
                    'enabled'
                ] = adaptive_braking
                wrench_config.setdefault('online_prediction_calibration', {})[
                    'enabled'
                ] = adaptive_braking
                wrench_config.setdefault('planar_braking_calibration', {})[
                    'enabled'
                ] = adaptive_braking or planar_braking
                if planar_braking:
                    wrench_config['planar_braking_only_calibration'] = True
                    wrench_config.setdefault('calibration_excitation', {})[
                        'enabled'
                    ] = False
                if targeted_braking:
                    # The targeted protocol is deliberately deterministic: it
                    # collects controlled high-speed +/-Y data at three brake
                    # durations.  Keep the ordinary mission untouched and do
                    # not let the adaptive controller replace those pulses.
                    wrench_config.setdefault('adaptive_braking_calibration', {})[
                        'enabled'
                    ] = False
                    wrench_config.setdefault('online_prediction_calibration', {})[
                        'enabled'
                    ] = True
                    wrench_config.setdefault('planar_braking_calibration', {}).update({
                        'enabled': True,
                        'tilt_levels_deg': [20.0],
                        'directions_xy': [[0.0, 1.0], [0.0, -1.0]],
                        'accelerate_durations_s': [0.32, 0.32, 0.32],
                        'brake_durations_s': [0.16, 0.20, 0.24],
                        'repetitions_per_duration': 2,
                    })
            controller = InteractionsControl(
                self.cf,
                self._safe_sleep,
                self.log_manager,
                calibration_mission,
                self.args.smooth_controller_rate,
                drone_id=self.args.drone_id,
                orchestrator_ip=(
                    self.manifest['controller']['ip'] if self.manifest else None
                ),
                force_sensor=self.force_sensor,
                sense_axis=self.args.sense_axis,
                sense_sign=self.args.sense_sign,
                sense_max_age_s=self.args.sense_max_age,
            )
            if getattr(self.args, 'mpc', False):
                controller.run_mpc_calibration()
            elif getattr(self.args, 'braking_test', False):
                controller.run_braking_test(
                    direction=getattr(self.args, 'braking_test_direction', None),
                    repetitions=getattr(self.args, 'braking_test_repetitions', None),
                )
            else:
                controller.run_calibration()
        except Exception as error:
            logging.error(
                "Calibration Error: %s\nTraceback:\n%s",
                error,
                traceback.format_exc(),
            )
            raise
    def run_multiple_orchestrated_missions(self):
        for i in range(len(self.missions)):
            self.orchestrated_mission(i)
            

    def orchestrated_mission(self, mission_index):
        mission = self.missions[mission_index]
        mission_setting = mission['drones'][self.args.drone_id]
        markers = mission.get('markers', [])
        target = list(mission_setting['target'])
        waypoints = [list(point) for point in mission_setting.get('waypoints', [])]
        position_offset = mission_setting.get('position_offset', None)
        low_level_setpoint = mission_setting.get('low_level_setpoint', [])
        velocity_commands = mission_setting.get('velocity_commands', [])
        motor_commands = mission_setting.get('motor_commands', [])
        rotation_test = mission_setting.get('rotation_test', [])
        follow = mission_setting.get('follow', False)
        relative_anchor = mission_setting.get('relative_anchor', False)
        params = mission_setting.get('params', {'linear': False, 'relative': False})
        angles = mission_setting.get('servos', [])
        pointers = mission_setting.get('pointers', [])
        delta_t = mission_setting['delta_t']
        iterations = mission_setting['iterations']
        led_color = mission_setting.get('color')
        led_setting = mission_setting.get('led', {})
        autotune = mission_setting.get('autotune', {'enabled': False})

        viewpoint_transform, base_offset = self._apply_viewpoint_transform(
            mission,
            target,
            waypoints,
            position_offset,
        )
        vp_offset = (
            viewpoint_transform['affine_translation']
            if viewpoint_transform is not None
            else [0.0, 0.0, 0.0]
        )
        ref_offset = self._compute_reference_offset(mission)
        self.viewpoint_offsets.append(vp_offset)
        self.reference_offsets.append(ref_offset)
        total_offset = [base_offset[0] + ref_offset[0],
                        base_offset[1] + ref_offset[1],
                        base_offset[2] + ref_offset[2]]
        if self.use_flowdeck:
            total_offset[2] -= 0.09

        if any(abs(v) > 1e-6 for v in total_offset):
            # Keep the initial target in the same corrected frame as the path.
            for point in [target, *waypoints]:
                for i in range(3):
                    point[i] += total_offset[i]

        if len(target) == 3:
            target.append(0.0)
        if len(target) == 4:
            target.append(0.0)
        x, y, z, yaw, _ = target

        dt = 3
        current_coord = self._get_latest_mocap_frame()["tvec"] if self.mocap else self.init_coord
        if current_coord:
            xi, yi, zi = current_coord
            dist = ((xi - x) ** 2 + (yi - y) ** 2 + (zi - z) ** 2) ** 0.5
            dt = 6 * dist

        if len(angles):
            if self.args.morphing:
                self.smooth_controller.add_update_callback(lambda: self.update_servos(base_angle=angles[0]))
            else:
                self.smooth_controller.set_group_values("servos", angles[0], duration=1.0)

        if not self.args.ground_test:
            self.hl_commander.go_to(x, y, z, yaw, dt, relative=False)
            self._safe_sleep(dt + 1)

        if self.manifest['mission']['require_handshake']:
            self.handshake(calibration_mission_index=mission_index)

        self.animation_start_times.append(time.time())
        if hasattr(self, 'animation_clock_samples'):
            self.animation_clock_samples.append(dict(phase='start',
                mission_index=len(self.animation_start_times)-1,
                animation_epoch_s=self.animation_start_times[-1], **clock_sample()))

        if len(pointers):
            self.smooth_controller.register_group(
                name="pointers",
                initial_values=pointers[0],
                callback=lambda vals: self.update_led(vals, led_setting, mission_index),
                always_callback=True
            )
            logger.info(f"Registered pointers with initial value: {pointers[0]}")
        elif led_setting.get('mode') == 'expression':
            def update_led_cb():
                self.update_led(pointers, led_setting, mission_index)
            self._led_update_callback = update_led_cb
            self.smooth_controller.add_update_callback(update_led_cb)
        elif led_color is not None:
            self.led.show_single_color(led_color)

        if getattr(self, '_fc_kid_active', False):
            from Interaction.fc_kid_active import run_hold
            run_hold(self, (x, y, z, yaw), delta_t)
        elif follow:
            leader_id = follow['id']
            leader_drone = self._get_drone_by_id(leader_id)
            if leader_drone:
                logger.info(f"following {leader_id}")
                if self.args.vicon_mode == "rigidbody":
                    leader_obj_name = leader_drone['obj_name']
                    self.mocap.subscribe_object(leader_obj_name,
                                                lambda frame: self._follow_with_offset(frame, follow['offset']))
                    self._safe_sleep(delta_t)
                    self.mocap.unsubscribe_object(leader_obj_name)
                elif self.args.vicon_mode == "pointcloud":
                    leader_target_pos = self.missions[mission_index]['drones'][leader_id]['target'][:3]
                    self.mocap.subscribe_point(leader_target_pos,
                                               lambda frame: self._follow_with_offset(frame, follow['offset']),
                                               name=leader_id)
                    self._safe_sleep(delta_t)
                    self.mocap.unsubscribe_point(leader_id)
                self.ll_commander.send_notify_setpoint_stop()
        elif len(low_level_setpoint):
            def position_setpoint_cb():
                self.ll_commander.send_position_setpoint(*low_level_setpoint)
            self.smooth_controller.add_update_callback(position_setpoint_cb)
            logger.info(f"send position setpoint {low_level_setpoint}")
            self._safe_sleep(delta_t)
            self.smooth_controller.remove_update_callback(position_setpoint_cb)
            self.ll_commander.send_notify_setpoint_stop()
        elif len(rotation_test):
            self.test_rotation_limit(*rotation_test)
        elif len(velocity_commands):
            self.follow_velocity_commands(velocity_commands)
        elif len(motor_commands):
            self.send_motor_commands(motor_commands, mission_index)
        elif autotune['enabled']:
            autotuner = PIDAutotuner(self, autotune)
            autotuner.run_autotune()
        else:
            anchor_waypoints = []
            if not len(waypoints):
                waypoints.append([target[0], target[1], target[2], target[3], delta_t])
            if len(waypoints[0]) == 4:
                for w in waypoints:
                    w.append(delta_t)
            if relative_anchor:
                anchor_id = relative_anchor['id']
                anchor_waypoints = self.missions[mission_index]['drones'][anchor_id]['waypoints']
                anchor_target = self.missions[mission_index]['drones'][anchor_id]['target'][:3]

                if not relative_anchor["method"] == "ekf":
                    for i in range(len(waypoints)):
                        # only convert x, y coordinates to relative coordinates for velocity commands
                        waypoints[i][0] = anchor_waypoints[i][0] - waypoints[i][0]
                        waypoints[i][1] = anchor_waypoints[i][1] - waypoints[i][1]
                        if relative_anchor.get("method") == "position_control":
                            waypoints[i][2] = anchor_waypoints[i][2] - waypoints[i][2]

                if relative_anchor["source"] == "mocap":
                    localization_method = self.do_mocap_relative_localization

                    self.mocap.subscribe_point(
                        anchor_target,
                        lambda frame: self._log_mocap(frame, group_name="anchor_frames"),
                        anchor_id
                    )
                elif relative_anchor["source"] == "tracker":
                    raise RuntimeError(
                        "relative-anchor tracking is not supported by the "
                        "world-frame high-rate localizer"
                    )

                if relative_anchor["method"] == "ekf":
                    # self._set_ignore_external_z()
                    self._set_position_sensitivity(self._external_position_std_dev())
                    self._set_orientation_sensitivity(self.cfg.ORIENTATION_STD_DEV)
                    self._initialize_ekf_relative_position()

                    self.smooth_controller.register_group(
                        name="anchor_position",
                        initial_values=anchor_waypoints[0],
                        callback=lambda vals: localization_method(vals, relative_anchor),
                        always_callback=True
                    )

                    self.send_vicon_to_cf = False
                    self.log_manager.add_log_entry("events", {"time": time.time(), "name": "sending_tracker_xy_vicon_z"})
                else:
                    self.smooth_controller.register_group(
                        name="relative_position",
                        initial_values=waypoints[0],
                        callback=lambda vals: localization_method(vals, relative_anchor),
                        always_callback=True
                    )

            if mission_setting.get("test"):
                # self._safe_sleep(5)
                # self._set_ignore_flowdeck_xy(1)
                # self.log_manager.add_log_entry("events", {"time": time.time(), "name": "flowdeck_xy_disabled"})
                # logger.info("Ignore flowdeck xy")
                # self._safe_sleep(5)
                # self.log_manager.add_log_entry("events", {"time": time.time(), "name": "start_increase_pid"})
                # logger.info("Fading PID values from flowdeck to standard PID values")
                # self._fade_pid_values(self.cfg.PID_VALUES_FLOWDECK, self.cfg.XY_PID_VALUES)
                # self.log_manager.add_log_entry("events", {"time": time.time(), "name": "end_increase_pid"})
                # logger.info("New PID values set")
                self.animation_start_times[-1] = time.time()

            self.run_control_loop(mission_index, waypoints, angles, pointers, params, delta_t, iterations, anchor_waypoints, relative=relative_anchor)

            if mission_setting.get("test"):
                self.send_vicon_to_cf = True
                # self._set_ignore_flowdeck_xy(0)
                # self.log_manager.add_log_entry("events", {"time": time.time(), "name": "flowdeck_xy_enabled"})
                # logger.info("enable flowdeck xy")
                # self.log_manager.add_log_entry("events", {"time": time.time(), "name": "start_decrease_pid"})
                # logger.info("Fading PID values from standard to flowdeck PID values")
                # self._fade_pid_values(self.cfg.XY_PID_VALUES, self.cfg.PID_VALUES_FLOWDECK)
                # self.log_manager.add_log_entry("events", {"time": time.time(), "name": "end_decrease_pid"})
                # logger.info("New PID values set")

            if relative_anchor:
                if relative_anchor["method"] == "ekf":
                    self.smooth_controller.remove_group("anchor_position")
                    self.log_manager.add_log_entry("events", {"time": time.time(), "name": "sending_vicon_xyz"})
                else:
                    self.smooth_controller.remove_group("relative_position")
                self.ll_commander.send_notify_setpoint_stop()

        self.animation_stop_times.append(time.time())
        if hasattr(self, 'animation_clock_samples'):
            self.animation_clock_samples.append(dict(phase='stop',
                mission_index=len(self.animation_stop_times)-1,
                animation_epoch_s=self.animation_stop_times[-1], **clock_sample()))

        if len(pointers):
            self.smooth_controller.remove_group("pointers")
        if not len(pointers) and led_setting.get('mode') == 'expression':
            self.smooth_controller.remove_update_callback(update_led_cb)
            self._led_update_callback = None

        if self.led:
            self.led.clear()

    def run_control_loop(self, mission_index, waypoints, angles, pointers, params, delta_t, iterations, anchor_waypoints, relative=False):
        elapsed_time = 0.0
        num_steps = max(len(waypoints), len(angles), len(pointers))
        if num_steps == 1:
            self._safe_sleep(waypoints[0][4])
            return

        for _ in range(iterations):
            if iterations > 1:
                if len(pointers):
                    self.smooth_controller.set_group_values("pointers", pointers[0], duration=0)
                sleep_duration = self.animation_start_times[mission_index] + elapsed_time + 0.1 - time.time()
                elapsed_time += 0.1
                self._safe_sleep(sleep_duration)

            for i in range(1, num_steps):
                duration = delta_t

                if i < len(waypoints):
                    duration = waypoints[i][4]
                    if relative:
                        if relative["method"] == "ekf":
                            self.smooth_controller.set_group_values("anchor_position", anchor_waypoints[i], duration=duration)
                            self.hl_commander.go_to(*waypoints[i], **params)
                            logger.info(f"go to {waypoints[i]}")
                        else:
                            self.smooth_controller.set_group_values("relative_position", waypoints[i], duration=duration)
                            logger.info(f"set relative position to {waypoints[i]} in {duration}")
                    else:
                        self.hl_commander.go_to(*waypoints[i], **params)
                        logger.info(f"go to {waypoints[i]}")
                if i < len(angles):
                    self.smooth_controller.set_group_values("servos", angles[i], duration=duration)
                if i < len(pointers):
                    self.smooth_controller.set_group_values("pointers", pointers[i], duration=duration)

                target_time = self.animation_start_times[mission_index] + elapsed_time + duration
                sleep_duration = target_time - time.time()
                elapsed_time += duration
                # If we are ahead of schedule, sleep the difference
                if sleep_duration > 0:
                    self._safe_sleep(sleep_duration)
                else:
                    # If sleep_duration is negative, we are lagging behind!
                    logger.warning(f"Lagging behind by {abs(sleep_duration):.3f}s")
    
    def _initialize_ekf_relative_position(self, retry_count=3, retry_delay=1):
        latest_pose = self.tracker.latest()
        if latest_pose is None or not latest_pose.pose_valid:
            if retry_count > 0:
                logger.warning("Tracker lost frame, cannot initialize EKF relative position.")
                time.sleep(retry_delay)
                return self._initialize_ekf_relative_position(retry_count - 1, retry_delay)
            else:
                raise RuntimeError("Tracker lost frame, cannot initialize EKF relative position after retries.")

        x, y, z = latest_pose.position
        self._set_initial_position(x, y, z, self.args.init_yaw)
        reset_estimator(self.cf)
        logger.info(f"Initialized EKF relative position")

    def _initialize_ekf_vicon(self):
        self._set_position_sensitivity(self.cfg.POSITION_STD_DEV)
        self._set_orientation_sensitivity(self.cfg.ORIENTATION_STD_DEV)
        xiv, yiv, ziv = self._get_latest_mocap_frame()["tvec"]
        self._set_initial_position(xiv, yiv, ziv, self.args.init_yaw)
        reset_estimator(self.cf)
        logger.info("Initialized EKF position")
        self.mocap.unsubscribe_point(self.args.drone_id)
        logger.info("unsubscribed mocap logger")
        self.mocap.subscribe_point([xiv, yiv, ziv], self._send_position, name=f"{self.args.drone_id}_midflight") 
        logger.info("subscribed mocap external position and logger")

    def do_mocap_relative_localization(self, gt_relative_position, config):
        localizing_latest_pose = np.array(self._get_latest_mocap_frame()["tvec"])
        anchor_latest_pose = np.array(self._get_latest_mocap_frame(group_name="anchor_frames")["tvec"])

        act_relative_position = anchor_latest_pose - localizing_latest_pose

        if config["method"] == "velocity_control":
            self.do_localization_veolocity_cmd(gt_relative_position[:3], act_relative_position)
        elif config["method"] == "position_control":
            self.do_localization_position_cmd(gt_relative_position[:3], anchor_latest_pose)
        
    
    def do_localization_veolocity_cmd(self, gt_relative_position, act_relative_position):
        act = np.array([act_relative_position[0], act_relative_position[1]])
        gt = np.array([gt_relative_position[0], gt_relative_position[1]])
        v = act - gt
        p = self.args.velocity_p
        v *= p
        z = gt_relative_position[2]
        self.ll_commander.send_hover_setpoint(v[0], v[1], 0, z)
        logger.debug(f"gt: {gt}")
        logger.debug(f"act: {act}")
        logger.debug(f"hover command: {v[0]}, {v[1]}, {z}")

    def do_localization_position_cmd(self, gt_relative_position, anchor_position):
        anchor = np.array(anchor_position)
        gt = np.array(gt_relative_position)
        localizing_position = anchor - gt
        self.ll_commander.send_position_setpoint(localizing_position[0], localizing_position[1], localizing_position[2], 0)

    def update_led(self, pointers, led_setting, mission_index=0):
        formula_str = led_setting["formula"]
        led_buffer = []
        current_time = time.time() - self.animation_start_times[mission_index]
        if self.mocap:
            x, y, z = self._get_latest_mocap_frame()["tvec"]
        else:
            x, y, z = 0, 0, 0
        context = {"t": current_time, "i": 0, "N": self.args.led_count, "math": math, "x": x, "y": y, "z": z, "random": random}

        for j, p in enumerate(pointers):
            context[f"p{j}"] = p

        for i in range(self.args.led_count):
            context["i"] = i
            # Evaluate the string
            rgb = eval(formula_str, {}, context)
            led_buffer.append(rgb)

        self.led.set_colors(led_buffer)

    def update_servos(self, base_angle):
        latest_angles = self._get_latest_angles()

        if latest_angles is None:
            return

        logger.info(f"angles: {base_angle}")

        roll_deg = latest_angles[0]

        if self.args.servo_type == "H":
            target = np.array([base_angle[0] + roll_deg, base_angle[1] + roll_deg], dtype=float)
            limits = [(0.0, 180.0), (180.0, 360.0)]
        elif self.args.servo_type == "V":
            target = np.array([base_angle[0] + roll_deg, base_angle[1] + roll_deg], dtype=float)
            limits = [(90.0, 270.0), (270.0, 450.0)]
        else:
            return

        # Keep values inside the configured servo range.
        for i, (lo, hi) in enumerate(limits):
            target[i] = float(np.clip(target[i], lo, hi))

        self.smooth_controller.set_group_values(
            "servos",
            target.tolist(),
            duration=0.0,
        )

    def run_servo(self, angles, delta_t, iterations):
        for _ in range(iterations):
            for a in angles:
                self.smooth_controller.set_group_values("servos", a, duration=1.0)
                self._safe_sleep(delta_t)

    def sync_pos_servo(self, waypoints, angles, iterations, params):
        start_time = time.time()
        elapsed_time = 0.0
        if len(angles) < len(waypoints):
            angles = angles + [angles[-1]] * (len(waypoints) - len(angles))
        for i in range(iterations):
            for j, (w, a) in enumerate(zip(waypoints, angles)):
                duration = w[4]
                self.hl_commander.go_to(*w, **params)
                logger.info(f"go to {w}")
                self.smooth_controller.set_group_values("servos", a, duration=duration)

                target_time = start_time + elapsed_time + duration
                sleep_duration = target_time - time.time()
                elapsed_time += duration
                # If we are ahead of schedule, sleep the difference
                if sleep_duration > 0:
                    self._safe_sleep(sleep_duration)
                else:
                    # If sleep_duration is negative, we are lagging behind!
                    logger.warning(f"Lagging behind by {abs(sleep_duration):.3f}s")

    def follow_velocity_commands(self, commands):
        dt = 1.0 / self.args.smooth_controller_rate

        for command in commands:
            start_t = time.time()
            vx, vy, yawrate, z, duration = command
            while time.time() - start_t < duration:
                self.ll_commander.send_hover_setpoint(vx, vy, yawrate, z)
                self._safe_sleep(dt)

        self.ll_commander.send_notify_setpoint_stop()

    def send_motor_commands_json(self, commands, mission_index):
        logger.info("Sending motor commands")

        # Load motor command log from JSON file
        json_path = commands[0] if isinstance(commands[0], str) else None
        if json_path is None:
            logger.error("motor_commands[0] must be a path to a JSON log file")
            return

        with open(json_path, 'r') as f:
            log_data = json.load(f)

        mot = log_data['cf_MOT_ACC']
        times = mot['time']
        m1_data = mot['params']['motor.m1']['data']
        m2_data = mot['params']['motor.m2']['data']
        m3_data = mot['params']['motor.m3']['data']
        m4_data = mot['params']['motor.m4']['data']

        logger.info(f"Loaded {len(times)} motor samples from {json_path}")

        self.cf.param.set_value('motorPowerSet.enable', '1')
        elapsed_time = 0.0

        for i in range(len(times)):
            m1, m2, m3, m4 = m1_data[i], m2_data[i], m3_data[i], m4_data[i]

            self.cf.param.set_value('motorPowerSet.m1', m1)
            self.cf.param.set_value('motorPowerSet.m2', m2)
            self.cf.param.set_value('motorPowerSet.m3', m3)
            self.cf.param.set_value('motorPowerSet.m4', m4)

            # Compute dt from recorded timestamps
            if i < len(times) - 1:
                dt = times[i + 1] - times[i]
            else:
                dt = 0

            target_time = self.animation_start_times[mission_index] + elapsed_time + dt
            sleep_duration = target_time - time.time()
            elapsed_time += dt

            if sleep_duration > 0:
                self._safe_sleep(sleep_duration)

        self.cf.param.set_value('motorPowerSet.m1', '0')
        self.cf.param.set_value('motorPowerSet.m2', '0')
        self.cf.param.set_value('motorPowerSet.m3', '0')
        self.cf.param.set_value('motorPowerSet.m4', '0')
        self.cf.param.set_value('motorPowerSet.enable', '0')
        logger.info("Stop sending motor commands")

    def send_motor_commands(self, commands, mission_index):
        logger.info("Sending motor commands")
        self.cf.param.set_value('motorPowerSet.enable', '1')
        elapsed_time = 0

        for m1, m2, m3, m4, dt in commands:
            self.cf.param.set_value('motorPowerSet.m1', m1)
            self.cf.param.set_value('motorPowerSet.m2', m2)
            self.cf.param.set_value('motorPowerSet.m3', m3)
            self.cf.param.set_value('motorPowerSet.m4', m4)

            target_time = self.animation_start_times[mission_index] + elapsed_time + dt
            sleep_duration = target_time - time.time()
            elapsed_time += dt

            if sleep_duration > 0:
                self._safe_sleep(sleep_duration)

        self.cf.param.set_value('motorPowerSet.m1', '0')
        self.cf.param.set_value('motorPowerSet.m2', '0')
        self.cf.param.set_value('motorPowerSet.m3', '0')
        self.cf.param.set_value('motorPowerSet.m4', '0')
        self.cf.param.set_value('motorPowerSet.enable', '0')
        logger.info("Stop sending motor commands")
        
    def test_rotation_limit(self, low_limit=400, high_limit=600, num_steps=3, duration=5):
        dt = 1.0 / self.args.smooth_controller_rate
        start_t = time.time()

        while time.time() - start_t < 2:
            self.ll_commander.send_position_setpoint(0.0, 0.0, self.args.takeoff_altitude, 0)
            self._safe_sleep(dt)

        for yawrate in np.linspace(low_limit, high_limit, num=num_steps):

            start_t = time.time()
            while time.time() - start_t < duration:
                self.ll_commander.send_hover_setpoint(0.0, 0.0, yawrate, self.args.takeoff_altitude)
                self._safe_sleep(dt)

            while time.time() - start_t < duration + 2:
                self.ll_commander.send_position_setpoint(0.0, 0.0, self.args.takeoff_altitude, 0)
                self._safe_sleep(dt)

        self.ll_commander.send_notify_setpoint_stop()

    def _raise_if_tracking_lost(self):
        """Abort the mission into stop() -> land(), which lands in place."""
        if not localizer_tracking_lost(self):
            return
        reason = getattr(self.tracker, 'tracking_lost_reason', None)
        if self.log_manager is not None:
            self.log_manager.add_log_entry("events", {
                "time": time.time(), "name": "tracking_lost", "reason": reason})
        self._prepare_for_emergency_landing()
        raise TrackingLostException(f"Localizer tracking lost: {reason}")

    def _safe_sleep_standalone(self, seconds):
        # Wake every 20 ms so a lost localizer is acted on promptly; the
        # battery event still interrupts the wait immediately.
        deadline = time.monotonic() + seconds
        while True:
            self._raise_if_tracking_lost()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if self.battery_critical.wait(timeout=min(remaining, 0.02)):
                self._prepare_for_emergency_landing()
                raise LowBatteryException(f"Battery Critical: {self.voltage:.2f}V")

    def _prepare_for_emergency_landing(self):
        """Mark the request and show red without changing control ownership.

        The caller immediately raises into ``Controller.__exit__`` and
        ``stop() -> land()``. Servo targets are handled once by stop().
        Sleeping here used to leave the current LL
        setpoint unrefreshed for 0.6 s, then notify before any HLC plan existed.
        Both actions can destabilize the aircraft. The centralized landing
        path now owns the acknowledged HLC transfer or streamed LL fallback.
        """
        self._emergency_landing_requested = True
        if self.led is not None:
            try:
                if self.smooth_controller is not None:
                    # Removal waits for any active callback under the updater's
                    # lock, so a pending animation cannot overwrite emergency red.
                    self.smooth_controller.remove_group("pointers")
                    if self._led_update_callback is not None:
                        self.smooth_controller.remove_update_callback(self._led_update_callback)
                        self._led_update_callback = None
                self.led.show_single_color(color=(255, 0, 0))
            except Exception:
                logger.exception('Emergency LED update failed; continuing emergency landing.')

    def _safe_sleep_orchestrated(self, duration):
        end_time = time.time() + duration
        # With the localizer flying the drone, poll fast enough to land
        # promptly when it loses tracking.
        poll_interval_ms = 20 if getattr(self, 'tracker', None) else 1000

        while True:
            if self.battery_critical.is_set():
                self._prepare_for_emergency_landing()
                raise LowBatteryException(f"Battery Critical: {self.voltage:.2f}V")
            self._raise_if_tracking_lost()

            # If duration is 0, remaining_seconds will be 0 or slightly negative.
            # use max(0, ...) to ensure poll(0), which is a non-blocking check.
            remaining_seconds = max(0, end_time - time.time())
            timeout_ms = int(min(poll_interval_ms, remaining_seconds * 1000))

            # This blocks until a message arrives OR timeout_ms passes.
            # If duration=0, this returns immediately with any pending messages.
            socks = dict(self.poller.poll(timeout_ms))

            # Process ZMQ Messages (if any)
            if self.sub_socket in socks:
                try:
                    msg = self.sub_socket.recv_json(flags=zmq.NOBLOCK)

                    if msg.get('cmd') == 'EMERGENCY':
                        self.log_manager.add_log_entry("events", {"time": time.time(), "name": "emergency_stop"})
                        self._prepare_for_emergency_landing()
                        raise EmergencyStopException("Orchestrator requested Emergency Stop")
                    elif msg.get('cmd') == 'SERVO_CALIBRATE':
                        from servo_calibration import handle_command
                        handle_command(self, msg)
                    elif msg.get('cmd') == 'START':
                        return True
                    elif msg.get('cmd') == 'PUSHER_MOVE' and msg.get('id') == self.args.drone_id:
                        waypoint = getattr(self, '_guarded_waypoint', None)
                        if waypoint is not None:
                            waypoint.request(msg.get('action'), msg.get('sequence'))
                except zmq.Again:
                    pass

            if time.time() >= end_time:
                break

    def _watch_battery(self, timestamp, data, logconf):
        voltage = data['pm.vbat']
        self.voltage = voltage
        logger.debug(f"Voltage: {voltage:.2f}V")
        if voltage < self.min_voltage:
            self.low_voltage_sample_count += 1
            if (
                self.low_voltage_sample_count
                >= self.battery_critical_consecutive_samples
                and not self.battery_critical.is_set()
            ):
                self.battery_critical.set()
                self.log_manager.add_log_entry("events", {
                    "time": time.time(),
                    "name": "battery_critical",
                    "voltage": voltage,
                    "threshold_v": self.min_voltage,
                    "threshold_source": getattr(self, 'battery_threshold_source',
                                                'config.MIN_LIHV_VOLT * 2'),
                    "consecutive_low_voltage_samples": (
                        self.low_voltage_sample_count
                    ),
                })
        else:
            self.low_voltage_sample_count = 0

    def _send_landing_confirmation(self, voltage):
        if self.args.orchestrated:
            self.push_socket.send_json({
                "id": self.args.drone_id,
                "status": "LANDED",
                "battery": voltage,
                "flight_duration": self.mission_duration
            })
            logger.info("Sent landing confirmation")

    def _set_pid_values(self, pid_dict):
        for param, value in pid_dict.items():
            self.cf.param.set_value(param, value)

    def _fade_pid_values(self, start_pid, end_pid, duration=2.0, steps=20):
        """Gradually transition PID values from start_pid to end_pid over a given duration."""
        common_keys = set(start_pid.keys()) & set(end_pid.keys())
        sleep_time = duration / steps
        
        for step in range(1, steps + 1):
            fraction = step / steps
            current_pid = {}
            for key in common_keys:
                start_val = float(start_pid[key])
                end_val = float(end_pid[key])
                current_pid[key] = start_val + (end_val - start_val) * fraction
            
            self._set_pid_values(current_pid)
            self._safe_sleep(sleep_time)

    def _activate_high_level_commander(self):
        self.cf.param.set_value('commander.enHighLevel', '1')
        self.cf.param.set_value('hlCommander.vland', '0.1')

    def _activate_pid_controller(self):
        self.cf.param.set_value('stabilizer.controller', '1')

    def _activate_mellinger_controller(self):
        self.cf.param.set_value('stabilizer.controller', '2')

    def _activate_kalman_estimator(self):
        self.cf.param.set_value('stabilizer.estimator', '2')

    def _activate_tumble_check(self):
        self.cf.param.set_value("supervisor.tmblChckEn", "1")

    def _set_orientation_sensitivity(self, std_dev):
        self.cf.param.set_value('locSrv.extQuatStdDev', std_dev)

    def _set_position_sensitivity(self, std_dev):
        self.cf.param.set_value('locSrv.extPosStdDev', std_dev)

    def _external_position_std_dev(self):
        if (self.args.tracker and not self.args.vicon
                and not getattr(self.args, 'save_tracker', False)):
            return self.cfg.LOCALIZER_POSITION_STD_DEV
        return self.cfg.POSITION_STD_DEV

    def _set_ignore_external_z(self, val=1):
        self.cf.param.set_value("locSrv.extPosIgnoreZ", str(val))

    def _set_ignore_flowdeck_xy(self, val=1):
        self.cf.param.set_value("flowdeck.ignoreXY", str(val))

    def _set_initial_position(self, x, y, z, yaw_rad):
        self.cf.param.set_value('kalman.initialX', x)
        self.cf.param.set_value('kalman.initialY', y)
        self.cf.param.set_value('kalman.initialZ', z)
        self.cf.param.set_value('kalman.initialYaw', yaw_rad)
        logger.info(f"Set initial position to ({x}, {y}, {z}) and yaw to {yaw_rad} radians ({math.degrees(yaw_rad)} degrees)")

    def _set_safe_servo_angles(self):
        if not self.servo or not self.smooth_controller:
            return
        if self.args.servo_type == "H":
            self.smooth_controller.set_group_values("servos", [0, 180], 0.5)
        elif self.args.servo_type == "V":
            self.smooth_controller.set_group_values("servos", [180, 360], 0.5)

    def _start_tracker_process(self):
        """Start the production high-rate localizer."""
        self.tracker_process = subprocess.Popen([
            self.args.localizer_bin,
            "--config", self.args.localizer_config,
            "--tag", self.args.tag,
        ])
        time.sleep(0.1)
        if self.tracker_process.poll() is not None:
            raise RuntimeError(
                f"high-rate localizer exited with code {self.tracker_process.returncode}")

    def _start_blinker_process(self):
        """Starts the external C++ blinker process for OOK markers."""
        params = [
            "/home/fls/fls-marker-localization/build/blinker",
            "--fps", str(self.args.tracker_encoder_rate),
            "--payload-size", str(self.args.payload_size),
            "--marker-id", str(self.args.marker_id),
        ]

        self.blinker_process = subprocess.Popen(params)

    def _trigger_failsafe(self):
        self.failsafe = True

    def _deck_callback(self, _, value_str):
        value = int(value_str)
        if value:
            self.deck_attached_event.set()

    def _send_position_no_log(self, frame):
        self.cf.extpos.send_extpos(*frame['tvec'])

    def _send_yaw_error(self, correction):
        send_yaw_error(
            self.cf, correction.yaw_error_rad, correction.stddev_rad
        )
        if self.log_manager is not None:
            self.log_manager.add_log_entry("yaw_correction", {
                "time": time.time(),
                "frame_id": correction.frame_id,
                "capture_timestamp": correction.capture_timestamp,
                "yaw_error_rad": correction.yaw_error_rad,
                "stddev_rad": correction.stddev_rad,
                "pnp_reprojection_rms_px": (
                    correction.pnp_reprojection_rms_px
                ),
                "feature_count": correction.feature_count,
                "image_span_px": correction.image_span_px,
                "valid_streak": correction.valid_streak,
            })

    def _send_position(self, frame):
        frame = self._prepare_mocap_forward_timing(frame)
        if getattr(self, 'contact_attitude_diagnostics_enabled', False):
            frame['mocap_estimator_input'] = (
                'extpos_position_only'
                if self.send_vicon_to_cf else 'not_forwarded'
            )
            frame['position_forwarded_to_onboard_ekf'] = bool(
                self.send_vicon_to_cf
            )
            frame['orientation_forwarded_to_onboard_ekf'] = False
        if self.send_vicon_to_cf:
            started = time.monotonic()
            self.cf.extpos.send_extpos(*frame['tvec'])
            self._finish_mocap_forward_timing(frame, started)
            if getattr(self, 'firmware_auto_brake_enabled', False):
                receive_s = (frame.get('mocap_timing') or {}).get(
                    'wait_return_monotonic_s')
                try:
                    if receive_s is None:
                        raise ValueError('Pi Vicon receive timestamp unavailable')
                    send_vicon_position_mirror(
                        self.cf, frame['tvec'],
                        pi_receive_monotonic_s=receive_s,
                    )
                    self._firmware_vicon_last_send_s = time.monotonic()
                    self._firmware_vicon_mirror_error = None
                except (ValueError, OverflowError, OSError) as error:
                    self._firmware_vicon_mirror_error = str(error)
        if getattr(self, '_imu_validation_capture', None) is not None:
            self._imu_validation_capture.on_pose(frame)
        self._log_mocap(frame)

    def _send_position_orientation(self, frame):
        frame = self._prepare_mocap_forward_timing(frame)
        if getattr(self, 'contact_attitude_diagnostics_enabled', False):
            frame['mocap_estimator_input'] = 'extpose_position_and_orientation'
            frame['position_forwarded_to_onboard_ekf'] = True
            frame['orientation_forwarded_to_onboard_ekf'] = True
        started = time.monotonic()
        self.cf.extpos.send_extpose(*frame['tvec'], *frame['quat'])
        self._finish_mocap_forward_timing(frame, started)
        if getattr(self, 'firmware_auto_brake_enabled', False):
            receive_s = (frame.get('mocap_timing') or {}).get(
                'wait_return_monotonic_s')
            try:
                if receive_s is None:
                    raise ValueError('Pi Vicon receive timestamp unavailable')
                send_vicon_position_mirror(
                    self.cf, frame['tvec'],
                    pi_receive_monotonic_s=receive_s,
                )
                self._firmware_vicon_last_send_s = time.monotonic()
                self._firmware_vicon_mirror_error = None
            except (ValueError, OverflowError, OSError) as error:
                self._firmware_vicon_mirror_error = str(error)
        self._log_mocap(frame)

    def _prepare_mocap_forward_timing(self, frame):
        # Add diagnostics only; frame['time'] and extpos payload stay unchanged.
        copied = dict(frame)
        copied['mocap_timing'] = dict(frame.get('mocap_timing', {}))
        copied['mocap_timing']['extpos_send_called'] = False
        return copied

    def _finish_mocap_forward_timing(self, frame, started):
        finished = time.monotonic()
        previous = getattr(self, '_last_extpos_send_monotonic_s', None)
        self._last_extpos_send_monotonic_s = started
        timing = frame['mocap_timing']
        returned = timing.get('wait_return_monotonic_s')
        timing.update(
            extpos_send_called=True,
            extpos_send_start_monotonic_s=started,
            extpos_send_duration_s=finished-started,
            extpos_send_interval_s=None if previous is None else started-previous,
            wait_return_to_send_s=None if returned is None else started-returned,
        )
        # This measures only a local API call, not radio delivery or estimator use.

    def _log_mocap_timing(self, timing):
        if self.log_manager is None:
            return
        # Sample queue health once per second, without flushing or waiting on I/O.
        now = time.monotonic()
        previous = getattr(self, '_last_mocap_queue_stats_s', None)
        if previous is None or now-previous >= 1.0:
            live_logger = getattr(self.log_manager, 'live_logger', None)
            stats = getattr(live_logger, 'stats_snapshot', None)
            if stats is not None:
                timing = dict(timing, logger_queue=stats())
            self._last_mocap_queue_stats_s = now
        self.log_manager.add_log_entry('mocap_timing', timing)

    def _log_mocap(self, frame, group_name='frames'):
        self.log_manager.add_log_entry(group_name, frame)

    def _get_latest_mocap_frame(self, group_name='frames'):
        return self.log_manager.groups[group_name][-1]

    def _get_latest_angles(self, window_size=5):

        latest_roll = self.log_manager.cf_log_data["stateEstimate.roll"]["data"][-1]
        latest_pitch = self.log_manager.cf_log_data["stateEstimate.pitch"]["data"][-1]
        latest_yaw = self.log_manager.cf_log_data["stateEstimate.yaw"]["data"][-1]

        if latest_roll is None or latest_pitch is None or latest_yaw is None:
            return None

        # [roll, pitch, yaw] in degrees
        latest_angles = [latest_roll, latest_pitch, latest_yaw]

        return latest_angles

    def _get_drone_by_id(self, drone_id):
        for drone in self.manifest['drones']:
            if drone['id'] == drone_id:
                return drone

    def _get_interaction_drone_ip(self):
        for drone in self.manifest['drones']:
            if self.mission.get('drones', {}).get(drone['id'], {}).get('interaction', False):
                return drone['ip']
        raise RuntimeError("No drone with 'interaction: true' found in mission config")

    def _follow_with_offset(self, frame, offset):
        x, y, z = frame['tvec']
        xo, yo, zo = offset
        self.ll_commander.send_position_setpoint(x + xo, y + yo, z + zo, 0)


if __name__ == '__main__':
    tag = f"{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}"
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default=tag, type=str, help="tag included in filename of saved log files")
    ap.add_argument('--imu-validation-session', help='saved IMU session for contact-free validation task')
    ap.add_argument('--imu-validation-output', help='new flight capture directory')
    ap.add_argument('--imu-validation-config', help='optional validation flight settings override')
    ap.add_argument("--drone-id", type=str, help="drone id")
    ap.add_argument("--orchestrated", action="store_true", help="orchestrated by orchestrator")
    ap.add_argument(
        "--crazysim", action="store_true",
        help=argparse.SUPPRESS,
    )
    ap.add_argument("--illumination", action="store_true", help="illumination application")
    ap.add_argument("--interaction", action="store_true", help="interaction application")
    ap.add_argument(
        "--active-septic-brake-test", action="store_true",
        help="single-flight active seventh-order brake test with a pre-arm plant-fit gate",
    )
    ap.add_argument(
        "--contact-attitude-run", type=int, choices=(1, 2, 3), default=None,
        help=(
            "three-flight shadow attitude protocol: 1=pointcloud/onboard "
            "mirror, 2=rigidbody position-only/custom inertial EKF, "
            "3=rigidbody full extpose/custom inertial EKF"
        ),
    )
    ap.add_argument(
        "--contact-attitude-shadow-no-vicon-position",
        action="store_true",
        help=(
            "after release, propagate the RPi shadow EKF from gyro and "
            "accelerometer only; Vicon remains available for evaluation and "
            "for the onboard estimator"
        ),
    )
    ap.add_argument(
        "--hover", action="store_true",
        help="move to world (0, 0, 1) and hold until stopped",
    )
    ap.add_argument(
        "--baseline", action="store_true",
        help=("baseline flight: HLC go_to from (0,-1,1) to (0,1,1) "
              "in 2s, hold 5s, then stream position commands back"),
    )
    ap.add_argument(
        "--sense", action="store_true",
        help=(
            "record Arduino potentiometer force and enable configured "
            "potentiometer-release coasting"
        ),
    )
    ap.add_argument(
        "--sense-port", default="/dev/serial0",
        help="Arduino UART device used by --sense (default: /dev/serial0)",
    )
    ap.add_argument(
        "--sense-baud", type=int, default=115200,
        help="Arduino UART baud rate used by --sense",
    )
    ap.add_argument(
        "--sense-spring-constant", type=float, default=0.16,
        help="force-sensor spring constant in N/mm",
    )
    ap.add_argument(
        "--sense-max-extension", type=float, default=10.4,
        help="potentiometer travel / released spring length in mm",
    )
    ap.add_argument(
        "--sense-axis", choices=["x", "y", "z"], default="y",
        help="body-frame sensor axis compared with the external-force estimate",
    )
    ap.add_argument(
        "--sense-sign", choices=[-1, 1], default=1, type=int,
        help="sensor-axis direction: +1 or -1",
    )
    ap.add_argument(
        "--sense-max-age", type=float, default=0.25,
        help="maximum sensor sample age in seconds before it is marked stale",
    )
    ap.add_argument(
        "--sense-power-poll-interval", type=float, default=0.5,
        help="seconds between Raspberry Pi power-health samples",
    )
    ap.add_argument(
        "--sense-startup-timeout", type=float, default=3.0,
        help="seconds to wait for the first valid Arduino sample",
    )
    ap.add_argument(
        "--calibrate", action="store_true",
        help=(
            "run only the contact-free wrench/XYZ excitation and save its "
            "calibration model"
        ),
    )
    ap.add_argument(
        "--mpc", action="store_true",
        help=(
            "automatically collect offline LMPC accelerate-to-rest "
            "trajectories on world +/-Y; uses the legacy attitude coast "
            "controller and never grants LMPC command authority"
        ),
    )
    ap.add_argument(
        '--planar-braking-calibration', action='store_true',
        help=('during --calibrate, reuse a saved XYZ fit, skip XYZ excitation, '
              'then collect the mission-configured fixed-pulse planar sweep'),
    )
    ap.add_argument(
        "--targeted-braking-calibration", action="store_true",
        help=("during --calibrate, collect a fixed 20-degree +/-Y sweep with "
              "0.32 s acceleration and 0.16/0.20/0.24 s braking pulses; "
              "adaptive pulse selection is disabled for this opt-in run"),
    )
    ap.add_argument(
        "--adaptive-braking-calibration",
        action=argparse.BooleanOptionalAction,
        default=None,
        help=("add online-model-guided planar attitude braking to "
              "--calibrate (default: disabled)"),
    )
    ap.add_argument(
        "--braking-test", action="store_true",
        help=("data-only attitude repeat test: 20 deg, paired 0.24s pulses, "
              "default alternating -Y/+Y three times; skip XYZ and preserve calibration"),
    )
    ap.add_argument(
        "--braking-test-direction", choices=('both', 'positive-y', 'negative-y'),
        default=None, help="world-axis trial direction; requires --braking-test (default: both)",
    )
    ap.add_argument(
        "--braking-test-repetitions", type=int, choices=(1, 2, 3), default=None,
        help="trials per selected direction; requires --braking-test (default: 3)",
    )
    ap.add_argument("--intractable-illumination", action="store_true", help="interaction application with illumination")
    ap.add_argument("--morphing", action="store_true", help="illumination application with morphing emulator")
    ap.add_argument("--takeoff-altitude", help="takeoff altitude", default=None, type=float)
    ap.add_argument("-t", help="flight duration", default=None, type=float)
    ap.add_argument("--led", help="Turn LEDs on", action="store_true", default=False)
    ap.add_argument("--led-brightness", type=float, default=1.0, help="change led brightness between 0 and 1")
    ap.add_argument("--led-count", type=int, default=50, help="Number of LEDs")
    ap.add_argument("--servo", help="Use servo", action="store_true", default=False)
    ap.add_argument("--servo-type", type=str, choices=["H", "V"], default="H", help="type of light bender servo setting")
    ap.add_argument("--servo-count", type=int, default=2, help="number of the servos")
    ap.add_argument("--servo-offsets", type=float, nargs="*", default=[0, 0], help="calibration offsets of the servos")
    ap.add_argument("--smooth-controller-rate", type=int, default=30, help="rate of smooth controller update loop")
    ap.add_argument("--check-deck", type=str, help="check if deck is attached, bcFlow2, bcZRanger2")
    ap.add_argument("--log", help="Enable logging", action="store_true", default=False)
    ap.add_argument("--cf-log-period", type=int, default=20, help="log period of cf logger in millisecond")
    ap.add_argument(
        '--cf-log-profile', choices=('localization', 'tuning'), default='localization',
        help=('FC log groups for illumination/hover: localization retains VEL_POS, '
              'ACC, GYRO and QUAT; tuning adds controller and motor groups. '
              '--cf-log-period sets non-tracker periods; tracker QUAT uses 5 ms.'),
    )
    ap.add_argument("--log-dir", help="Log variables to the given directory", type=str, default="./logs")
    ap.add_argument("--tracker", help="Enable the high-rate marker localizer",
                    action="store_true", default=False)
    ap.add_argument("--save-tracker", action="store_true", default=False,
                    help="Run and record the localizer without sending its position or yaw to the FC; overrides --tracker")
    ap.add_argument(
        "--localizer-bin",
        default="/home/fls/fls-marker-localization/high_rate_localizer/build/fls_localizer",
        help="path to the production fls_localizer executable",
    )
    ap.add_argument(
        "--localizer-config",
        default="/home/fls/fls-marker-localization/high_rate_localizer/config/localizer.json",
        help="path to the production localizer configuration",
    )
    ap.add_argument("--localizer-timeout", type=float, default=15.0)
    ap.add_argument("--landing-tile", type=int, nargs=2)
    # Accepted while deployment manifests migrate from the deprecated tracker.
    ap.add_argument("--track-aruco", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--tracker-encoder-rate", type=int, default=50, help="id encoder rate")
    ap.add_argument("--marker-id", type=int, default=0, help="ID of the blinking marker")
    ap.add_argument("--target-id", type=int, default=0, help="ID of the anchor to track")
    ap.add_argument("--payload-size", type=int, default=4, help="size of the payload")
    ap.add_argument("--velocity-p", type=float, default=1.0, help="velocity gain for tracker-based velocity control")
    ap.add_argument("--vicon", action="store_true", help="localize using Vicon and save tracking data")
    ap.add_argument("--mocap-type", default="vicon",
                    help="motion-capture system type (default: vicon)")
    ap.add_argument("--mocap-ip", default="192.168.1.39",
                    help="motion-capture server IP or hostname")
    ap.add_argument("--vicon-source-metadata", action="store_true",
                    help=("opt-in Vicon frame number, timecode and pipeline latency "
                          "diagnostics in mocap_timing; requires --log and a "
                          "patched motioncapture package"))
    ap.add_argument("--vicon-async-callbacks", action="store_true",
                    help="receive immutable Vicon snapshots continuously; callbacks consume only the latest snapshot")
    ap.add_argument("--mocap-ready-timeout", type=float, default=15.0,
                    help="maximum pre-arm wait for a fresh tracked Vicon pose")
    ap.add_argument("--vicon-full-pose", action="store_true",
                    help="if passed send both position and orientation otherwise send only position")
    ap.add_argument(
        "--vicon-rigidbody-position-only", metavar="RIGID_BODY_NAME",
        help=("track this Vicon rigid body, log its position and orientation, "
              "and forward only XYZ to the flight controller; requires --log"),
    )
    ap.add_argument("--obj-name", type=str,
                    help="object name in mocap system, works with --vicon.")
    ap.add_argument("--vicon-mode", default="mixed", choices=["rigidbody", "pointcloud", "mixed"], help="Tracking mode")
    ap.add_argument("--init-pos", type=float, nargs=3, help="Initial point x y z", default=[0.0, 0.0, 0.0])
    ap.add_argument("--init-yaw", type=float, help="Initial yaw (radians)", default=0)
    ap.add_argument("--landing-yaw", type=float, help="Landing yaw (radians)", default=0)
    ap.add_argument("--save-vicon", action="store_true", help="track with vicon and save the data")
    ap.add_argument("-v", "--verbose", help="Print logs if logging is enabled", action="store_true", default=False)
    ap.add_argument("--trajectory", type=str, help="path to trajectory file to follow")
    ap.add_argument("--ground-test", action="store_true", help="run mission without flying")
    ap.add_argument("--simple-takeoff", action="store_true", help="takeoff and land")
    ap.add_argument("--rotation-test", action="store_true", help="test rotation rate")
    ap.add_argument("--xy-tune", action="store_true", help="forward/back left/right flight pattern")
    ap.add_argument("--z-tune", action="store_true", help="up/down flight pattern")
    ap.add_argument("--skip-arm", action="store_true", help="skip arming the drone")
    ap.add_argument("--skip-takeoff", action="store_true", help="run mission without taking off")
    ap.add_argument("--skip-landing", action="store_true", help="run mission without landing")
    ap.add_argument("--radio", type=str, help="specify the CrazyRadio URI (e.g., 'radio://0/6/1M/E7E7E7E704')")
    ap.add_argument("--droneless", action="store_true", help="run mission without connecting to fc")
    ap.add_argument("--viewpoint", type=float, nargs=3, help="actual camera viewpoint coordinates x y z which will be used to offset the waypoints", default=None)
    ap.add_argument(
        "--viewpoint-offset",
        type=float,
        nargs=3,
        default=None,
        metavar=("DX", "DY", "DZ"),
        help=(
            "preflight RGB-camera position correction actual-minus-authored "
            "in world metres; takes precedence over --viewpoint"
        ),
    )
    ap.add_argument(
        "--viewpoint-yaw-offset",
        type=float,
        default=0.0,
        metavar="RADIANS",
        help=(
            "preflight RGB-camera viewing-yaw correction in world radians; "
            "rotates mission XY about the authored camera"
        ),
    )
    ap.add_argument("--reference", type=float, nargs=3, help="actual reference coordinates x y z which will be used to offset the waypoints", default=None)
    ap.add_argument("--anchor", type=float, nargs=3, help="actual anchor coordinates x y z", default=None)
    ap.add_argument("--controller-type", type=str, choices=["pid", "mellinger"], help="pid or mellinger", default="pid")
    ap.add_argument(
        "--pid-attitude-source",
        choices=("standard", "post-release-15state"),
        default="standard",
        help=(
            "roll/pitch estimate used by PID; post-release-15state is an "
            "experimental CrazySim-only contact/release ESKF source"
        ),
    )
    ap.add_argument("--autotune", action="store_true", help="run automatic pid tuner")

    args = ap.parse_args()
    if args.active_septic_brake_test:
        if not (args.orchestrated and args.interaction and args.sense
                and args.log and args.vicon_rigidbody_position_only
                and args.smooth_controller_rate == 100
                and args.cf_log_period == 10):
            ap.error(
                '--active-septic-brake-test requires --orchestrated '
                '--interaction --sense --log '
                '--vicon-rigidbody-position-only NAME '
                '--smooth-controller-rate 100 --cf-log-period 10'
            )
        if (args.crazysim or args.radio or args.droneless or args.ground_test
                or args.skip_arm or args.skip_takeoff or args.skip_landing
                or args.contact_attitude_run is not None):
            ap.error(
                '--active-septic-brake-test requires a normal USB hardware '
                'flight without skip/ground/contact-attitude overrides'
            )
    if args.vicon_rigidbody_position_only is not None:
        rigid_body_name = args.vicon_rigidbody_position_only.strip()
        if not rigid_body_name:
            ap.error('--vicon-rigidbody-position-only requires a nonempty name')
        if args.vicon_full_pose:
            ap.error('--vicon-rigidbody-position-only cannot use --vicon-full-pose')
        if args.save_vicon:
            ap.error('--vicon-rigidbody-position-only cannot use --save-vicon')
        if not args.log:
            ap.error('--vicon-rigidbody-position-only requires --log')
        args.vicon = True
        args.vicon_mode = 'rigidbody'
        args.obj_name = rigid_body_name
    if args.vicon_async_callbacks and not (args.vicon or args.save_vicon):
        ap.error('--vicon-async-callbacks requires Vicon capture')
    if args.vicon_source_metadata and not args.log:
        ap.error('--vicon-source-metadata requires --log')
    if args.vicon_source_metadata and not (args.vicon or args.save_vicon):
        ap.error('--vicon-source-metadata requires Vicon capture')
    try:
        validate_repeat_test_options(args)
    except ValueError as error:
        ap.error(str(error))
    if args.imu_validation_session:
        if (not args.calibrate or not args.imu_validation_output or not args.vicon
                or args.vicon_full_pose or args.tracker
                or args.ground_test or args.droneless or args.skip_arm
                or args.skip_takeoff or args.skip_landing or args.controller_type != 'pid'):
            ap.error('IMU validation requires --calibrate --log --vicon with standard PID takeoff/landing, without full-pose/tracker/skip modes')
    elif args.imu_validation_output:
        ap.error('--imu-validation-output requires --imu-validation-session')
    experiment_modes = (
        args.interaction, args.calibrate, args.braking_test, args.mpc,
        args.baseline, args.hover,
    )
    if sum(bool(mode) for mode in experiment_modes) > 1:
        ap.error(
            '--interaction, --calibrate, --braking-test, --mpc, '
            '--baseline, and --hover are '
            'mutually exclusive'
        )
    if args.targeted_braking_calibration and (
            not args.calibrate or args.interaction or args.braking_test
            or args.mpc or args.ground_test):
        ap.error(
            '--targeted-braking-calibration requires --calibrate without '
            '--interaction, --braking-test, or --ground-test'
        )
    if args.planar_braking_calibration and (
            not args.calibrate or args.targeted_braking_calibration
            or args.adaptive_braking_calibration is True
            or args.ground_test or args.crazysim):
        ap.error(
            '--planar-braking-calibration requires hardware --calibrate '
            'without targeted/adaptive braking or ground-test'
        )
    if args.adaptive_braking_calibration is not None and (
            not args.calibrate or args.interaction or args.braking_test
            or args.mpc):
        ap.error(
            '--[no-]adaptive-braking-calibration requires --calibrate '
            'without --interaction or --braking-test'
        )
    if args.sense and not args.log:
        ap.error('--sense requires --log so sensor and estimate data are recorded')
    crazysim_mode_valid = bool(
        (args.interaction and args.sense) or args.calibrate
    )
    if args.crazysim and not (
            args.orchestrated and crazysim_mode_valid
            and isinstance(args.radio, str)
            and args.radio.startswith('udp://')):
        ap.error(
            '--crazysim requires --orchestrated, a udp:// radio URI, and '
            'either --interaction --sense or --calibrate'
        )
    if args.pid_attitude_source == 'post-release-15state' and (
            args.controller_type != 'pid' or not args.crazysim):
        ap.error(
            '--pid-attitude-source post-release-15state requires '
            '--controller-type pid and --crazysim'
        )
    if args.calibrate and not args.log:
        ap.error('--calibrate requires --log so the fitted response is recorded')
    if args.calibrate and args.smooth_controller_rate < 50:
        ap.error(
            '--calibrate requires --smooth-controller-rate 50 or higher so '
            'each 0.32s attitude step has enough fit samples'
        )
    mpc_conflicts = (
        ('sense', args.sense),
        ('illumination', args.illumination),
        ('intractable-illumination', args.intractable_illumination),
        ('morphing', args.morphing),
        ('autotune', args.autotune),
        ('simple-takeoff', args.simple_takeoff),
        ('rotation-test', args.rotation_test),
        ('xy-tune', args.xy_tune),
        ('z-tune', args.z_tune),
        ('trajectory', args.trajectory is not None),
        ('ground-test', args.ground_test),
        ('droneless', args.droneless),
        ('skip-takeoff', args.skip_takeoff),
        ('skip-landing', args.skip_landing),
    )
    if args.mpc:
        for name, enabled in mpc_conflicts:
            if enabled:
                ap.error('--mpc cannot be combined with --' + name)
    if args.mpc and not args.log:
        ap.error('--mpc requires --log so raw states and actual sends are retained')
    if args.mpc and not args.orchestrated:
        ap.error('--mpc must be launched through orchestrator.py --mpc')
    if args.mpc and args.smooth_controller_rate != 100:
        ap.error('--mpc requires --smooth-controller-rate 100')
    if args.mpc and args.cf_log_period != 10:
        ap.error('--mpc requires --cf-log-period 10 ms')
    baseline_conflicts = (
        ('sense', args.sense),
        ('illumination', args.illumination),
        ('intractable-illumination', args.intractable_illumination),
        ('morphing', args.morphing),
        ('autotune', args.autotune),
        ('simple-takeoff', args.simple_takeoff),
        ('rotation-test', args.rotation_test),
        ('xy-tune', args.xy_tune),
        ('z-tune', args.z_tune),
        ('trajectory', args.trajectory is not None),
        ('ground-test', args.ground_test),
        ('droneless', args.droneless),
        ('skip-takeoff', args.skip_takeoff),
        ('skip-landing', args.skip_landing),
    )
    if args.baseline:
        for name, enabled in baseline_conflicts:
            if enabled:
                ap.error('--baseline cannot be combined with --' + name)
    if args.baseline and not args.log:
        ap.error('--baseline requires --log')
    if args.baseline and not args.orchestrated:
        ap.error('--baseline must be launched through orchestrator.py --baseline')
    if args.baseline and args.smooth_controller_rate != 100:
        ap.error('--baseline requires --smooth-controller-rate 100')
    if args.baseline and args.cf_log_period != 10:
        ap.error('--baseline requires --cf-log-period 10 ms')
    hover_conflicts = (
        ('sense', args.sense),
        ('illumination', args.illumination),
        ('intractable-illumination', args.intractable_illumination),
        ('morphing', args.morphing),
        ('autotune', args.autotune),
        ('simple-takeoff', args.simple_takeoff),
        ('rotation-test', args.rotation_test),
        ('xy-tune', args.xy_tune),
        ('z-tune', args.z_tune),
        ('trajectory', args.trajectory is not None),
        ('ground-test', args.ground_test),
        ('droneless', args.droneless),
        ('skip-takeoff', args.skip_takeoff),
        ('skip-landing', args.skip_landing),
    )
    if args.hover:
        for name, enabled in hover_conflicts:
            if enabled:
                ap.error('--hover cannot be combined with --' + name)
    if args.sense_spring_constant <= 0.0:
        ap.error('--sense-spring-constant must be positive')
    if args.sense_max_extension <= 0.0:
        ap.error('--sense-max-extension must be positive')
    if args.sense_max_age <= 0.0 or args.sense_startup_timeout <= 0.0:
        ap.error('--sense timing values must be positive')
    if args.sense_power_poll_interval <= 0.0:
        ap.error('--sense-power-poll-interval must be positive')
    if not math.isfinite(args.mocap_ready_timeout) or args.mocap_ready_timeout <= 0.0:
        ap.error('--mocap-ready-timeout must be positive and finite')
    if not math.isfinite(args.localizer_timeout) or args.localizer_timeout <= 0.0:
        ap.error('--localizer-timeout must be positive and finite')

    with Controller(args) as c:
        try:
            c.start()
        except LowBatteryException as e:
            logger.error(e)
        except EmergencyStopException as e:
            logger.error(e)
        except TrackingLostException as e:
            logger.error(e)
