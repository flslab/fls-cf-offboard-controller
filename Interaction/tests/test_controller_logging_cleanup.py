"""Logging diagnostics must not disable existing landing and cleanup behavior."""
import ast
import math
from pathlib import Path
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from Interaction.command_wrapper import CommandWrapper
from Interaction.commander_handoff import HandoffError
from Interaction.live_logger import LiveLoggerError

ROOT = Path(__file__).resolve().parents[2]


def methods(names, **namespace):
    tree = ast.parse((ROOT/'controller.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controller')
    selected = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    exec(compile(ast.Module(body=selected, type_ignores=[]), 'controller.py', 'exec'), namespace)
    return namespace


class LoggingCleanupTests(unittest.TestCase):
    def test_disconnected_landing_sends_nothing_and_never_confirms(self):
        namespace = methods({'land'})
        controller = SimpleNamespace(cf=SimpleNamespace(link=None),
            _send_landing_confirmation=Mock(), flying=True)
        with self.assertRaisesRegex(ConnectionError, 'link is disconnected'):
            namespace['land'](controller)
        controller._send_landing_confirmation.assert_not_called()
        self.assertTrue(controller.flying)

    def test_exit_preserves_primary_exception_and_reports_cleanup_failure(self):
        log = Mock()
        exit_method = methods({'__exit__'}, logger=log)['__exit__']
        controller = SimpleNamespace(stop=Mock(side_effect=OSError('cleanup')))
        primary = ConnectionError('USB disconnected')
        self.assertIsNone(exit_method(controller, type(primary), primary, None))
        log.exception.assert_called_once()
        with self.assertRaisesRegex(OSError, 'cleanup'):
            exit_method(controller, None, None, None)

    def test_landing_and_sensor_failures_do_not_skip_remaining_cleanup(self):
        namespace = methods({'stop'}, time=SimpleNamespace(time=lambda: 10), logger=Mock())
        failure = ConnectionError('USB disconnected')
        controller = SimpleNamespace(
            mission_start_time=0, servo=None, land=Mock(side_effect=failure),
            bat_logger=Mock(), mocap=Mock(), force_sensor=Mock(),
            rpi_power_monitor=Mock(), log_manager=Mock(),
            args=SimpleNamespace(log_dir='/unused', tag='test'), animation_start_times=[],
            animation_stop_times=[], viewpoint_offsets=[], reference_offsets=[],
            tracker_process=None, blinker_process=None, smooth_controller=Mock(),
            led=Mock(), disconnect=Mock())
        controller.bat_logger.stop.side_effect = OSError('no link')
        with self.assertRaises(ConnectionError) as caught:
            namespace['stop'](controller)
        self.assertIs(caught.exception, failure)
        for name in ('bat_logger', 'mocap', 'force_sensor', 'rpi_power_monitor',
                     'log_manager', 'smooth_controller', 'led'):
            getattr(controller, name).stop.assert_called_once()
        controller.disconnect.assert_called_once()
        namespace['stop'](controller)
        controller.land.assert_called_once()

    def test_battery_critical_requires_two_consecutive_low_samples(self):
        namespace = methods({'_watch_battery'}, logger=Mock(), time=Mock())
        logs = Mock()
        controller = SimpleNamespace(
            voltage=None,
            min_voltage=7.0,
            low_voltage_sample_count=0,
            battery_critical_consecutive_samples=2,
            battery_critical=Event(),
            log_manager=logs,
        )
        watch = namespace['_watch_battery']

        watch(controller, 0, {'pm.vbat': 6.9}, None)
        self.assertFalse(controller.battery_critical.is_set())
        self.assertEqual(controller.low_voltage_sample_count, 1)

        watch(controller, 1, {'pm.vbat': 7.1}, None)
        self.assertFalse(controller.battery_critical.is_set())
        self.assertEqual(controller.low_voltage_sample_count, 0)

        watch(controller, 2, {'pm.vbat': 6.8}, None)
        watch(controller, 3, {'pm.vbat': 6.7}, None)
        self.assertTrue(controller.battery_critical.is_set())
        self.assertEqual(controller.low_voltage_sample_count, 2)
        logs.add_log_entry.assert_called_once()
        event = logs.add_log_entry.call_args.args[1]
        self.assertEqual(event['consecutive_low_voltage_samples'], 2)

        watch(controller, 4, {'pm.vbat': 6.6}, None)
        logs.add_log_entry.assert_called_once()

    def test_crazysim_existing_hlc_owner_returns_before_landing(self):
        handoff = Mock()
        namespace = methods({'land'}, time=Mock(), math=math, logger=Mock(),
                            CommandWrapper=CommandWrapper, HandoffError=HandoffError,
                            handoff_to_high_level=handoff)
        logs = Mock()
        logs.get_latest_cf_log_data.side_effect = [0.1, 0.2, 1.0]
        controller = SimpleNamespace(
            args=SimpleNamespace(skip_landing=False, takeoff_altitude=1.,
                                 init_yaw=0., vicon=False, crazysim=True),
            hl_commander=Mock(), ll_commander=Mock(), cf=Mock(), log_manager=logs,
            voltage=4.2, init_coord=[0., -1., 0.], flying=True,
            mission={'takeoff_speed': .5}, use_flowdeck=False,
            _interaction_high_level_active=True,
            _send_landing_confirmation=Mock(),
        )
        namespace['land'](controller)
        self.assertEqual([call.args[2] for call in handoff.call_args_list], ['go_to', 'land'])
        self.assertEqual(handoff.call_args_list[0].args[3:6], (0., -1., 1.))
        controller.cf.param.set_value.assert_called_with('hlCommander.pRelVel', '0')
        controller.hl_commander.stop.assert_called_once_with()
        self.assertFalse(controller.flying)
        controller._send_landing_confirmation.assert_called_once_with(4.2)

    def test_firmware_emergency_returns_before_landing(self):
        handoff = Mock()
        namespace = methods({'land'}, time=Mock(), math=math, logger=Mock(),
                            CommandWrapper=CommandWrapper, HandoffError=HandoffError,
                            handoff_to_high_level=handoff)
        logs = Mock()
        logs.get_latest_cf_log_data.side_effect = [0.1, -0.2, 1.0]
        controller = SimpleNamespace(
            args=SimpleNamespace(skip_landing=False, takeoff_altitude=1.,
                                 init_yaw=0., vicon=True, crazysim=False),
            hl_commander=Mock(), ll_commander=Mock(), cf=Mock(), log_manager=logs,
            voltage=7.4, init_coord=[0., 0., 0.], flying=True,
            mission={'takeoff_speed': .5}, use_flowdeck=False,
            firmware_auto_brake_enabled=True,
            _interaction_high_level_active=False,
            _land_with_low_level=Mock(),
            _send_landing_confirmation=Mock(),
        )
        controller._emergency_landing_requested = True
        namespace['land'](controller)
        self.assertEqual([call.args[2] for call in handoff.call_args_list], ['go_to', 'land'])
        self.assertEqual(handoff.call_args_list[0].args[3:6], (0., 0., 1.))
        controller._land_with_low_level.assert_not_called()
        controller.cf.param.set_value.assert_called_with('hlCommander.pRelAuto', '0')
        self.assertFalse(controller.flying)

    def test_guarded_waypoint_lands_without_another_goto(self):
        handoff = Mock()
        namespace = methods({'land'}, time=Mock(), math=math, logger=Mock(),
                            CommandWrapper=CommandWrapper, HandoffError=HandoffError,
                            handoff_to_high_level=handoff)
        logs = Mock()
        logs.get_latest_cf_log_data.side_effect = [1.0, 0.2, 1.0]
        controller = SimpleNamespace(
            args=SimpleNamespace(skip_landing=False, takeoff_altitude=1.0, vicon=True),
            hl_commander=Mock(), ll_commander=Mock(), cf=Mock(), log_manager=logs,
            voltage=7.4, init_coord=[0.0, 0.0, 0.0], flying=True,
            mission=None, use_flowdeck=False, _guarded_waypoint=object(),
            _send_landing_confirmation=Mock(),
        )

        namespace['land'](controller)

        handoff.assert_called_once_with(
            controller.ll_commander, controller.hl_commander, 'land', 0.1, 2.0,
            dry_run=False,
        )
        controller.hl_commander.stop.assert_called_once_with()
        self.assertFalse(controller.flying)

    def test_compressed_interaction_pose_is_used_for_return_and_stale_pose_is_not(self):
        for age in (.01, .5):
            with self.subTest(age=age):
                handoff = Mock()
                decode = Mock(return_value=([.1, .2, 1.1], None, None, None))
                namespace = methods({'land'}, time=SimpleNamespace(time=lambda: 100., sleep=Mock()),
                    math=math, logger=Mock(), CommandWrapper=CommandWrapper,
                    HandoffError=HandoffError, handoff_to_high_level=handoff,
                    decode_kinematic_packet=decode)
                logs = Mock()
                logs.get_latest_cf_log_data.return_value = None
                logs.get_latest_group_log_time.side_effect = lambda group: 100.-age if group == 'FIRMWARE_KIN' else None
                logs.get_nearest_group_log_data.return_value = ({'packet': True}, 0.)
                controller = SimpleNamespace(
                    args=SimpleNamespace(skip_landing=False, takeoff_altitude=1., init_yaw=0., vicon=True),
                    hl_commander=Mock(), ll_commander=Mock(), cf=Mock(), log_manager=logs,
                    voltage=7.4, init_coord=[-.5, -.8, .1], flying=True,
                    mission={}, use_flowdeck=False, firmware_auto_brake_enabled=True,
                    _send_landing_confirmation=Mock())
                namespace['land'](controller)
                commands = [call.args[2] for call in handoff.call_args_list]
                self.assertEqual(commands, ['go_to', 'land'] if age < .1 else ['land'])
                if age < .1:
                    self.assertEqual(handoff.call_args_list[0].args[3:6], (-.5, -.8, 1.1))

    def test_emergency_prepare_shows_red_without_changing_flight_control(self):
        namespace = methods({'_prepare_for_emergency_landing'})
        controller = SimpleNamespace(
            _set_safe_servo_angles=Mock(), led=Mock(), ll_commander=Mock(),
            smooth_controller=None)
        namespace['_prepare_for_emergency_landing'](controller)
        controller._set_safe_servo_angles.assert_not_called()
        controller.led.show_single_color.assert_called_once_with(color=(255, 0, 0))
        controller.ll_commander.send_notify_setpoint_stop.assert_not_called()
        self.assertTrue(controller._emergency_landing_requested)

    def test_emergency_unregisters_led_updates_before_showing_red(self):
        prepare = methods({'_prepare_for_emergency_landing'})['_prepare_for_emergency_landing']
        for expression_callback in (None, Mock()):
            with self.subTest(expression=expression_callback is not None):
                calls = Mock()
                controller = SimpleNamespace(
                    led=calls.led, smooth_controller=calls.smooth,
                    _led_update_callback=expression_callback,
                )
                prepare(controller)
                expected = [call.smooth.remove_group("pointers")]
                if expression_callback is not None:
                    expected.append(call.smooth.remove_update_callback(expression_callback))
                expected.append(call.led.show_single_color(color=(255, 0, 0)))
                self.assertEqual(calls.mock_calls, expected)
                self.assertIsNone(controller._led_update_callback)
                self.assertTrue(controller._emergency_landing_requested)

    def test_emergency_prepare_without_led_still_requests_landing(self):
        prepare = methods({'_prepare_for_emergency_landing'})['_prepare_for_emergency_landing']
        controller = SimpleNamespace(led=None)
        prepare(controller)
        self.assertTrue(controller._emergency_landing_requested)

    def test_emergency_led_failure_still_requests_landing(self):
        log = Mock()
        prepare = methods({'_prepare_for_emergency_landing'}, logger=log)['_prepare_for_emergency_landing']
        controller = SimpleNamespace(led=Mock(), smooth_controller=None)
        controller.led.show_single_color.side_effect = OSError('SPI failed')
        prepare(controller)
        self.assertTrue(controller._emergency_landing_requested)
        log.exception.assert_called_once()

    def test_battery_and_emergency_stop_paths_show_red_before_raising(self):
        class BatteryAbort(Exception):
            pass

        class EmergencyAbort(Exception):
            pass

        namespace = methods(
            {'_prepare_for_emergency_landing', '_safe_sleep_standalone',
             '_safe_sleep_orchestrated'},
            logger=Mock(), time=SimpleNamespace(time=lambda: 10.),
            LowBatteryException=BatteryAbort, EmergencyStopException=EmergencyAbort,
            zmq=SimpleNamespace(NOBLOCK=1, Again=BlockingIOError),
        )
        for mode in ('standalone_battery', 'orchestrated_battery', 'emergency_stop'):
            with self.subTest(mode=mode):
                controller = SimpleNamespace(
                    led=Mock(), smooth_controller=None, battery_critical=Event(), voltage=6.7,
                    log_manager=Mock(), poller=Mock(), sub_socket=Mock(),
                )
                controller._prepare_for_emergency_landing = lambda: namespace[
                    '_prepare_for_emergency_landing'](controller)
                if mode == 'emergency_stop':
                    controller.poller.poll.return_value = [(controller.sub_socket, 1)]
                    controller.sub_socket.recv_json.return_value = {'cmd': 'EMERGENCY'}
                    expected = EmergencyAbort
                else:
                    controller.battery_critical.set()
                    expected = BatteryAbort
                sleep = namespace['_safe_sleep_standalone' if mode == 'standalone_battery'
                                  else '_safe_sleep_orchestrated']
                with self.assertRaises(expected):
                    sleep(controller, 0)
                controller.led.show_single_color.assert_called_once_with(color=(255, 0, 0))
                self.assertTrue(controller._emergency_landing_requested)

    def test_sticky_logger_failure_does_not_block_existing_landing(self):
        def handoff(low, high, name, *args, **kwargs):
            kwargs.pop('dry_run', None)
            getattr(high, name)(*args, **kwargs)
            low.send_notify_setpoint_stop()
        namespace = methods({'land'}, time=Mock(), math=math, logger=Mock(),
                            CommandWrapper=CommandWrapper, HandoffError=HandoffError,
                            handoff_to_high_level=handoff)
        failure = LiveLoggerError('disk failed')
        record = Mock(side_effect=failure)
        high, low = Mock(), Mock()
        live_logger = Mock()
        live_logger.stats_snapshot.return_value = {'error': 'disk failed'}
        logs = Mock(live_logger=live_logger)
        logs.get_latest_cf_log_data.side_effect = [0.1, 0.2, 1.0]
        controller = SimpleNamespace(
            args=SimpleNamespace(skip_landing=False, takeoff_altitude=1., init_yaw=0., vicon=True),
            hl_commander=CommandWrapper(high, record), ll_commander=CommandWrapper(low, record),
            cf=Mock(), log_manager=logs, voltage=7.4, init_coord=[0, 0, 0],
            flying=True, mission={'takeoff_speed': .5}, use_flowdeck=False,
            _send_landing_confirmation=Mock(),
        )
        original_logger = controller.hl_commander.log_function
        with self.assertLogs('Interaction.command_wrapper', level='ERROR'):
            namespace['land'](controller)
        self.assertEqual(low.send_notify_setpoint_stop.call_count, 2)
        high.go_to.assert_called_once()
        high.land.assert_called_once_with(.1, 2.)
        high.stop.assert_called_once_with()
        self.assertFalse(controller.flying)
        self.assertIs(controller.hl_commander.log_function, original_logger)
        controller._send_landing_confirmation.assert_called_once_with(7.4)
        with self.assertRaises(LiveLoggerError):
            controller.hl_commander.takeoff(1, 2)
        high.takeoff.assert_not_called()

    def test_handoff_timeout_uses_low_level_fallback_not_high_level_stop(self):
        helper = Mock(side_effect=HandoffError('missing ACK'))
        namespace = methods({'land'}, time=Mock(), math=math, logger=Mock(),
                            CommandWrapper=CommandWrapper, HandoffError=HandoffError,
                            handoff_to_high_level=helper)
        logs = Mock()
        logs.get_latest_cf_log_data.side_effect = [0.1, .2, 1.] * 2
        controller = SimpleNamespace(
            args=SimpleNamespace(skip_landing=False, takeoff_altitude=1., init_yaw=0., vicon=True),
            hl_commander=Mock(), ll_commander=Mock(), cf=Mock(), log_manager=logs,
            voltage=7.4, init_coord=[0, 0, 0], flying=True,
            mission={'takeoff_speed': .5}, use_flowdeck=False,
            _land_with_low_level=Mock(), _send_landing_confirmation=Mock())
        namespace['land'](controller)
        controller._land_with_low_level.assert_called_once_with(
            controller.ll_commander, .1, .2, 1., .1, 2.)
        controller.hl_commander.stop.assert_not_called()
        controller.ll_commander.send_notify_setpoint_stop.assert_not_called()

    def test_low_level_fallback_streams_through_descent_and_settling(self):
        for position in ((.1, .2, 1.), (None, None, None)):
            with self.subTest(position=position):
                clock = [0.]
                sent = []
                low = Mock()
                low.send_position_setpoint.side_effect = lambda *args: sent.append((clock[0], args[2]))
                low.send_zdistance_setpoint.side_effect = lambda *args: sent.append((clock[0], args[3]))
                namespace = methods(
                    {'_land_with_low_level'}, math=math,
                    time=SimpleNamespace(monotonic=lambda: clock[0],
                                         sleep=lambda dt: clock.__setitem__(0, clock[0]+dt)))
                controller = SimpleNamespace(args=SimpleNamespace(takeoff_altitude=1., init_yaw=0.))
                namespace['_land_with_low_level'](controller, low, *position, .1, 2.)
                self.assertGreaterEqual(len(sent), 150)
                self.assertLessEqual(max(b[0]-a[0] for a, b in zip(sent, sent[1:])), .020001)
                self.assertTrue(all(b[1] <= a[1]+1e-9 for a, b in zip(sent, sent[1:])))
                self.assertAlmostEqual(sent[-1][1], .1)
                self.assertGreaterEqual(sent[-1][0], 3.)
                low.send_notify_setpoint_stop.assert_not_called()
                low.send_stop_setpoint.assert_called_once_with()

    def test_close_failure_reaches_disconnect_and_is_still_reported(self):
        namespace = methods({'stop'}, time=SimpleNamespace(time=lambda: 10), logger=Mock())
        failure = LiveLoggerError('final flush failed')
        logs = Mock()
        logs.stop.side_effect = failure
        controller = SimpleNamespace(
            mission_start_time=0, servo=None, land=Mock(), bat_logger=None, mocap=None,
            force_sensor=None, rpi_power_monitor=None, log_manager=logs,
            args=SimpleNamespace(log_dir='/unused', tag='test'), animation_start_times=[],
            animation_stop_times=[], viewpoint_offsets=[], reference_offsets=[],
            tracker_process=None, blinker_process=None, smooth_controller=Mock(),
            led=Mock(), disconnect=Mock(),
        )
        with self.assertRaises(LiveLoggerError) as caught:
            namespace['stop'](controller)
        self.assertIs(caught.exception, failure)
        controller.land.assert_called_once()
        controller.smooth_controller.stop.assert_called_once()
        controller.led.stop.assert_called_once()
        controller.disconnect.assert_called_once()

    def test_setup_registers_group_before_start_for_strict_loggers(self):
        mocap_factory, clock = Mock(), Mock()
        logs = SimpleNamespace(groups={})
        logs.add_log_group = lambda name: logs.groups.setdefault(name, [])
        logs.add_log_entry = lambda group, data: logs.groups[group].append(data)
        namespace = methods({'setup_motion_capture'}, time=clock, logger=Mock(), Mocap=mocap_factory)
        controller = SimpleNamespace(
            args=SimpleNamespace(vicon=True, save_vicon=False, vicon_full_pose=False,
                                 vicon_mode='pointcloud', init_pos=[0, 0, 0], drone_id='test'),
            log_manager=logs, mission={}, _log_mocap=Mock(), _send_position=Mock(),
            _log_mocap_timing=lambda data: logs.add_log_entry('mocap_timing', data),
        )
        mocap_factory.return_value.start.side_effect = lambda: controller._log_mocap_timing({'frame_id': 0})
        with patch.dict('sys.modules', {
            'mocap': SimpleNamespace(Mocap=mocap_factory),
        }):
            namespace['setup_motion_capture'](controller)
        self.assertEqual(logs.groups['mocap_timing'], [{'frame_id': 0}])
        self.assertIs(mocap_factory.call_args.kwargs['timing_callback'], controller._log_mocap_timing)
        controller.log_manager = None
        mocap_factory.return_value.start.side_effect = None
        with patch.dict('sys.modules', {
            'mocap': SimpleNamespace(Mocap=mocap_factory),
        }):
            namespace['setup_motion_capture'](controller)
        self.assertIsNone(mocap_factory.call_args.kwargs['timing_callback'])


if __name__ == '__main__':
    unittest.main()
