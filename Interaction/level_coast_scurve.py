"""Non-blocking contact estimator selection and the existing FC curve transport.

The paired hardware build exposes Kalman=2 and PostReleaseVicon15=3 as two
views of one running Kalman task. Switching between them does not reset it.
Only the firmware's matching terminal notice can complete an accepted curve.
"""

import errno
import math
import threading
import time
from uuid import uuid4

from Interaction.firmware_parameter_confirmation import confirm_firmware_mode_parameters
from Interaction.impulse_stop import IMPULSE_EDGE_WAIT_S
from Interaction.post_release_firmware_control_event import (
    FirmwareBrakeMonitor, FirmwareBrakeMonitorError, FirmwareHoldNotification,
    FirmwareReleaseRejectedError, handoff_pi_release_to_firmware,
)


class ContactEstimatorSelector:
    """Select the FC output view; disabling writes leaves its curve predictor running."""

    DEFAULT = 2
    CONTACT = 3
    PARAMETER = 'stabilizer.estimator'

    def __init__(self, cf, *, switching_enabled=True):
        self.cf = cf
        self.switching_enabled = switching_enabled
        self.prepared = False
        self._lock = threading.Lock()
        self._requested = self.DEFAULT
        self._confirmed = None
        self._deadline = None
        self._callback = self._updated

    def prepare(self):
        # Confirm the paired hardware capabilities, the active PID, and the
        # ordinary estimator before arming. No experimental estimator pre-arm.
        confirm_firmware_mode_parameters(self.cf.param, expected={
            self.PARAMETER: self.DEFAULT, 'stabilizer.controller': 1,
            'kalmanPRel.feedback': 2, 'hlCommander.pRelEnd': 1,
            'hlCommander.pRelHoldG': 0,
        })
        self.cf.param.add_update_callback(group='stabilizer', name='estimator', cb=self._callback)
        self._confirmed = self.DEFAULT
        self.prepared = True

    def _updated(self, name, value):
        if name != self.PARAMETER:
            return
        try:
            value = int(value)
        except (TypeError, ValueError):
            return
        with self._lock:
            if value == self._requested:
                self._confirmed = value

    def request(self, contact, now=None):
        if not self.prepared:
            raise RuntimeError('S-curve contact estimator was not prepared before takeoff')
        contact = contact and self.switching_enabled
        requested = self.CONTACT if contact else self.DEFAULT
        calibration = getattr(self.cf, '_estimator_hover_xy', None)
        if contact and calibration is not None and not calibration.ready:
            raise RuntimeError('estimator-3 XY calibration has not been acknowledged and settled')
        with self._lock:
            if requested == self._requested:
                return
            self._requested = requested
            self._confirmed = None
            self._deadline = (time.monotonic() if now is None else now) + .5
        self.cf.param.set_value(self.PARAMETER, str(requested))
        # Queue an explicit read behind the write, without blocking setpoints.
        self.cf.param.request_param_update(self.PARAMETER)

    def ready(self, now=None):
        with self._lock:
            if self._confirmed == self._requested:
                return True
            now = time.monotonic() if now is None else now
            if now >= self._deadline:
                raise RuntimeError('S-curve estimator switch was not confirmed within 0.5 s')
            return False

    def close(self):
        # No worker can enqueue a late contact write after this restoration.
        try:
            if self.switching_enabled:
                self.cf.param.set_value(self.PARAMETER, str(self.DEFAULT))
        finally:
            if self.prepared:
                self.cf.param.remove_update_callback(group='stabilizer', name='estimator', cb=self._callback)
            self.prepared = False


class FirmwareSCurveCoast:
    def __init__(self, owner, selector, *, defer_estimator_restore=False):
        self.owner = owner
        self.selector = selector
        self.defer_estimator_restore = defer_estimator_restore
        self.session = uuid4().int & 0xFFFFFFFF
        self.sequence = 0
        self.completion = None
        self.monitor = None
        self.hold_notice = None
        self.hold_confirmed_at = None
        self.impulse_heading_rad = None
        self.started_at = None
        self.active = False
        self.distance_controlled = False
        brake = owner.mission['Interaction']['config']['wrench_interaction']['firmware_auto_brake']
        from Interaction.realtime_jerking import configure_realtime_jerking
        self.realtime_jerking = configure_realtime_jerking(
            brake.get('realtime_jerking', False), brake.get('stop_deceleration_m_s2', 3.6))
        self.max_plan_time_s = float(brake.get('stop_max_time_s', 6.))
        self.endpoint_tracking = (brake.get('impulse_stop') or {}).get('endpoint_tracking', False)
        # Endpoint convergence can continue after the nominal reference ends.
        self.timeout_s = self.max_plan_time_s + (2. if self.endpoint_tracking else 1.)

    def begin(self, *, height, release_monotonic_s, sample_id=0, impulse_request=None, velocity_xy=None):
        owner = self.owner
        request_options = {}
        jerking = {}
        if self.realtime_jerking is not None:
            jerking = self.realtime_jerking.at_release(velocity_xy, self.max_plan_time_s)
            request_options['jerking_duration_s'] = jerking['pi_requested_jerking_s']
        if impulse_request is not None:
            request_options['distance_request'] = tuple(impulse_request[key] for key in
                ('stop_distance_m', 'stop_limit_m', 'stop_heading_rad'))
        owner.lo_commander.send_zdistance_setpoint(0., 0., 0., float(height))
        owner._translation_exit_target = None
        baseline, receipt = owner._firmware_brake_status_snapshot()
        self.started_at = time.monotonic()
        self.monitor = FirmwareBrakeMonitor(
            started_monotonic_s=self.started_at, baseline_receipt_time_s=receipt,
            baseline_timeouts=baseline.get('hlCommander.pRelAutoTime'))
        self.completion = FirmwareHoldNotification(owner.cf, session_id=self.session, sequence=self.sequence)
        self.completion.__enter__()
        try:
            event = handoff_pi_release_to_firmware(
                owner.cf, session_id=self.session, sequence=self.sequence,
                arduino_sample_ms=int(sample_id or 0),
                pi_receive_monotonic_ns=int(round(release_monotonic_s * 1e9)),
                firmware_auto_brake_armed=True, **request_options)
        except FirmwareReleaseRejectedError as error:
            packet, details = owner._capture_firmware_release_rejection(
                receipt, baseline_reject_count=baseline.get('hlCommander.pRelAutoRej'))
            error.add_firmware_diagnostics(packet)
            owner._log_event('Firmware Release Event Rejected', details)
            self.cancel()
            # Only a fresh, unambiguous low-speed refusal may skip braking.
            # Combined bounds failures, missing diagnostics and other ACKs
            # still propagate through the existing flight-safety path.
            if (error.ack_errno == errno.ERANGE
                    and details.get('fresh_post_release_packet') is True
                    and (error.diagnostics.get('firmware_reject_reason'),
                         error.diagnostics.get('firmware_reject_detail'))
                    in ((7, 4), (4, 1))):
                return False
            raise
        except Exception:
            self.cancel()
            raise
        owner._translation_high_level_active = True
        self.active = True
        self.distance_controlled = impulse_request is not None
        self.impulse_heading_rad = (None if impulse_request is None
                                    else impulse_request['stop_heading_rad'])
        self.hold_notice = None
        owner._log_event('Firmware Post-Release Brake Handoff', {
            **event, **(impulse_request or {}), **jerking, 'brake_mode': 'scurve'})
        print('[interaction] coast: s-curve', flush=True)
        return True

    def poll(self, now):
        if not self.active:
            return False
        packet, receipt = self.owner._firmware_brake_status_snapshot()
        self.owner._check_firmware_brake_monitor_safety(packet)
        notice = self.hold_notice if self.hold_notice is not None else self.completion.wait(0.)
        try:
            result = self.monitor.observe(packet, receipt_time_s=receipt, now_wall_s=time.time(),
                                          now_monotonic_s=now, notice=notice)
        except FirmwareBrakeMonitorError as error:
            from Interaction.interactions import StaleLocalizationError
            if error.code in ('status_expired', 'readiness_lost'):
                raise StaleLocalizationError(str(error)) from error
            raise
        for name, details in result['events']:
            self.owner._log_event(name, details)
        if self.hold_notice is None:
            if result['hold_confirmed']:
                self.owner.check_interaction_boundary(notice['hold_position_m'])
                self.completion.acknowledge()
                self.completion.__exit__(None, None, None)
                self.completion = None
                self.hold_notice = notice
                self.hold_confirmed_at = now
                if not self.defer_estimator_restore:
                    self.selector.request(False, now)
                endpoint_tracking = self.distance_controlled and self.endpoint_tracking
                self.owner._log_event('Level Coast S-Curve Completed', {
                    **notice, 'completion_condition': ('impulse_endpoint_handoff' if endpoint_tracking
                                                       else 'firmware_curve_endpoint'),
                    'velocity_threshold_used': endpoint_tracking})
                print('[interaction] s-curve done: firmware hold' if self.defer_estimator_restore
                      else '[interaction] s-curve done -> default estimator', flush=True)
            elif now - self.started_at > self.timeout_s:
                raise RuntimeError(f'S-curve did not report its completed endpoint within {self.timeout_s:g} s')
        elif result['health'] == 'fresh' and packet.get('hlCommander.pRelAutoSt') != 4:
            raise RuntimeError('S-curve firmware left terminal hold before position handoff')
        return result['hold_confirmed'] and (self.defer_estimator_restore or self.selector.ready(now))

    def position_correction(self, position, motion_position, height, now_wall_s):
        """Map the measured remaining impulse travel into a Vicon XY goal."""
        packet, age = self.owner.log_manager.get_nearest_group_log_data('IMPULSE_EDGE', now_wall_s)
        if (packet is None or age is None or age > IMPULSE_EDGE_WAIT_S
                or packet.get('prTerm.session') != self.session
                or packet.get('prTerm.seq') != self.sequence
                or packet.get('prTerm.impValid') != 1
                or packet.get('prTerm.impStatus') != 1):
            return None

        target = packet.get('prTerm.impTarget')
        at_hold = packet.get('prTerm.impAlong')
        if (target is None or at_hold is None or not math.isfinite(target)
                or not math.isfinite(at_hold) or target <= 0.):
            return None

        axis = (math.cos(self.impulse_heading_rad), math.sin(self.impulse_heading_rad))
        # impAlong is latched at firmware hold. Advance it by the onboard
        # displacement since that hold, before the estimator view is restored.
        hold_position = self.hold_notice['hold_position_m']
        since_hold = sum(a * (p - h) for a, p, h in zip(axis, position, hold_position))
        along = at_hold + since_hold
        remaining = max(0., target - along)
        goal = [motion_position[i] + axis[i] * remaining for i in range(2)] + [height]
        return {'session_id': self.session, 'sequence': self.sequence,
                'target_distance_m': target, 'distance_at_firmware_hold_m': at_hold,
                'distance_at_pi_takeover_m': along, 'remaining_distance_m': remaining,
                'goal_m': goal}

    def cancel(self):
        # The next LL packet takes control and cancels the FC plan. Merely
        # unregistering this listener is not an ownership transfer.
        if self.completion is not None:
            self.completion.__exit__(None, None, None)
            self.completion = None
        self.active = False
        self.distance_controlled = False
        self.hold_notice = None
        self.hold_confirmed_at = None
        self.impulse_heading_rad = None
        self.sequence = (self.sequence + 1) & 0xFFFF
        if not self.sequence:
            self.session = uuid4().int & 0xFFFFFFFF
