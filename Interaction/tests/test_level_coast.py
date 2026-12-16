import copy
from contextlib import nullcontext
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from controller import Controller, LowBatteryException
from Interaction.interactions import (
    InteractionsControl, StaleLocalizationError, BoundaryExceededError, ViconMotionUnavailable,
)
from Interaction.level_coast import (
    LevelCoastCycle, VelocityContactDetector, validate_level_coast,
)
from Interaction.onboard_wrench_interaction_pipeline import OnboardMomentumWrenchPipeline
from Interaction.tests.test_wrench_interactions_integration import FakeCommander, FakeOnboardLogManager
from Interaction.mission_profiles import resolve_mission_profiles


def configuration(detector='potentiometer'):
    return {
        'behavior': 'level_coast', 'detection_method': detector,
        'duration': .85, 'grace_time': .10,
        'level_coast': {'stop_speed_m_s': .03,
            'velocity': {'onset_dwell_s': .01, 'release_dwell_s': .01}},
        'virtual_object': {
            'contact_detection': {'force_threshold_n': .18, 'onset_dwell_s': .01},
            'release_behavior': {'unloaded_force_n': .17, 'unloaded_dwell_s': .01}},
        'wrench_interaction': {
            'state_source': 'onboard', 'shadow_mode': False,
            'startup_bias_calibration_enabled': False,
            'firmware_auto_brake': {'enabled': False},
            'initial_contact_arming': {'stationary_dwell_s': .02},
            'detection': {'yaw': {'enabled': False}, 'translation': {
                'onset_evidence_s': .001, 'release_time_s': .01,
                'release_projection_axes': [0, 1]}},
        },
    }


class LevelCoastStateTests(unittest.TestCase):
    def test_initial_motion_is_opt_in_and_stays_below_velocity_onset(self):
        config=configuration('vel')
        self.assertFalse(validate_level_coast(config, sensor_available=True)['initial_motion']['enabled'])
        config['level_coast']['initial_motion']={'enabled':True,'speed_m_s':.10}
        with self.assertRaisesRegex(ValueError, 'velocity onset threshold'):
            validate_level_coast(config,sensor_available=True)

    def test_smooth_hover_transition_defaults_on_and_requires_boolean(self):
        config = configuration()
        self.assertTrue(validate_level_coast(config, sensor_available=True)['smooth_hover_transition'])
        config['level_coast']['smooth_hover_transition'] = False
        self.assertFalse(validate_level_coast(config, sensor_available=True)['smooth_hover_transition'])
        for value in ('false', 0, 1, None, [], {}):
            with self.subTest(value=value):
                config['level_coast']['smooth_hover_transition'] = value
                with self.assertRaisesRegex(ValueError, 'smooth_hover_transition'):
                    validate_level_coast(config, sensor_available=True)

    def test_coasting_switch_defaults_on_and_requires_boolean(self):
        config = configuration()
        self.assertTrue(validate_level_coast(config, sensor_available=True)['coasting_enabled'])
        config['level_coast']['coasting_enabled'] = False
        self.assertFalse(validate_level_coast(config, sensor_available=True)['coasting_enabled'])
        for value in ('false', 0, 1, None, [], {}):
            with self.subTest(value=value):
                config['level_coast']['coasting_enabled'] = value
                with self.assertRaisesRegex(ValueError, 'coasting_enabled'):
                    validate_level_coast(config, sensor_available=True)

    def test_direct_hold_captures_release_position_despite_speed_or_pending_delay(self):
        for mode in ('orientation', 'position', 'scurve'):
            for grace_start in ('release', 'speed_threshold'):
                with self.subTest(mode=mode, grace_start=grace_start):
                    cycle = LevelCoastCycle([0, 0, 1], .03, .5, grace_start, .25,
                                           coast_command_mode=mode, coasting_enabled=False)
                    cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
                    cycle.update([.1, 0, 1], [.2, 0, 0], .1, started=True)
                    # Low speed alone is not a release for model/pot.
                    cycle.update([.2, 0, 1], [0, 0, 0], .11)
                    self.assertEqual(cycle.phase, 'contact')
                    cycle.update([.3, .2, 1.2], [.4, .2, 0], .12, released=True)
                    self.assertEqual(cycle.phase, 'grace')
                    self.assertFalse(cycle.level)
                    self.assertFalse(cycle.delay_pending)
                    np.testing.assert_allclose(cycle.hold_position, [.3, .2, 1])
                    self.assertEqual(cycle.grace_started, .12)
                    self.assertEqual(cycle.stop_status([.4, .2, 0])['stop_speed_metric'],
                                     'detector_release')
                    cycle.update([.5, .4, 1], [.2, 0, 0], .4, started=True)
                    self.assertEqual(cycle.phase, 'grace')
                    np.testing.assert_allclose(cycle.hold_position, [.3, .2, 1])
                    cycle.update([.5, .4, 1], [0, 0, 0], .63)
                    self.assertEqual(cycle.phase, 'ready' if grace_start == 'release' else 'prepare')

    def test_estimator_switch_defaults_to_release_and_rejects_unknown_edges(self):
        config = configuration()
        self.assertEqual(validate_level_coast(config, sensor_available=True)['estimator_switch_at'], 'release')
        config['level_coast']['estimator_switch_at'] = 'never'
        self.assertEqual(validate_level_coast(config, sensor_available=True)['estimator_switch_at'], 'never')
        for value in ('contact', '', None, True, ['release']):
            with self.subTest(value=value):
                config['level_coast']['estimator_switch_at'] = value
                with self.assertRaisesRegex(ValueError, 'estimator_switch_at'):
                    validate_level_coast(config, sensor_available=True)

    def test_scurve_completes_only_on_notice_regardless_of_speed(self):
        for grace_start in ('release', 'speed_threshold'):
            cycle = LevelCoastCycle([0, 0, 1], .03, .5, grace_start, coast_command_mode='scurve')
            cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
            cycle.update([0, 0, 1], [.2, 0, 0], .1, started=True)
            cycle.update([.1, 0, 1], [0, 0, 0], .2, released=True)
            self.assertEqual(cycle.phase, 'coast')  # Zero speed is not completion.
            cycle.update([.2, 0, 1], [-.4, 0, 0], .3)
            self.assertEqual(cycle.phase, 'coast')
            cycle.update([.3, 0, 1], [.4, 0, 0], .4,
                         curve_completed=True, curve_hold_position=[.5, .1, 1.1])
            self.assertEqual(cycle.phase, 'grace')  # High speed cannot veto completion.
            np.testing.assert_allclose(cycle.hold_position, [.5, .1, 1.1])
            self.assertEqual(cycle.grace_started, .2 if grace_start == 'release' else .4)

    def test_coast_mode_inherits_contact_and_rejects_invalid_values(self):
        config = configuration()
        options = validate_level_coast(config, sensor_available=True)
        self.assertEqual(options['command_mode'], 'orientation')
        self.assertEqual(options['coast_command_mode'], 'orientation')
        config['level_coast']['command_mode'] = 'position'
        self.assertEqual(validate_level_coast(config, sensor_available=True)['coast_command_mode'], 'position')
        for key in ('command_mode', 'coast_command_mode'):
            for bad in ('ori', 'pos', '', None, True, ['position']):
                with self.subTest(key=key, bad=bad):
                    invalid = configuration()
                    invalid['level_coast'][key] = bad
                    with self.assertRaisesRegex(ValueError, key):
                        validate_level_coast(invalid, sensor_available=True)

    def test_delay_keeps_position_and_remembers_early_release(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .03, 'release', .1)
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([.1, 0, 1], [.2, 0, 0], 1., started=True)
        self.assertEqual(cycle.phase, 'contact')
        self.assertFalse(cycle.level)
        self.assertTrue(cycle.detection_enabled(1.01))  # Release remains active.
        np.testing.assert_allclose(cycle.hold_position, [0, 0, 1])
        cycle.update([.2, 0, 1], [.01, 0, 0], 1.02, released=True)
        self.assertEqual(cycle.phase, 'coast')
        self.assertEqual(cycle.grace_started, 1.02)
        self.assertFalse(cycle.detection_enabled(1.09))
        cycle.update([.3, 0, 1], [.01, 0, 0], 1.09)
        self.assertFalse(cycle.level)
        cycle.update([.3, 0, 1], [.01, 0, 0], 1.11)
        self.assertTrue(cycle.level)  # First ori only after the entire delay.
        cycle.update([.3, 0, 1], [.01, 0, 0], 1.12)
        self.assertEqual(cycle.phase, 'ready')
        np.testing.assert_allclose(cycle.hold_position, [.3, 0, 1])

    def test_coast_preemption_restarts_delay_and_holds_current_xy(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .03, 'release', .1)
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [.2, 0, 0], 1., started=True)
        cycle.update([.1, 0, 1], [.2, 0, 0], 1.2, released=True)
        self.assertTrue(cycle.level)
        cycle.update([.5, .2, 1.2], [.2, 0, 0], 1.3, started=True)
        self.assertFalse(cycle.level)
        np.testing.assert_allclose(cycle.hold_position, [.5, .2, 1.])
        cycle.update([.6, .2, 1.], [.2, 0, 0], 1.39)
        self.assertFalse(cycle.level)
        cycle.update([.6, .2, 1.], [.2, 0, 0], 1.41)
        self.assertTrue(cycle.level)

    def test_delay_constant_must_be_finite_and_nonnegative(self):
        for value in (-.1, float('nan'), float('inf')):
            with self.subTest(value=value), patch('Interaction.level_coast.DETECTION_TO_ORI_DELAY_S', value):
                with self.assertRaisesRegex(ValueError, 'DETECTION_TO_ORI_DELAY_S'):
                    validate_level_coast(configuration(), sensor_available=True)

    def test_release_grace_can_preempt_coast_and_restarts_each_release(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .3, 'release')
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [.2, 0, 0], .1, started=True)
        cycle.update([0, 0, 1], [.2, 0, 0], 1., released=True)
        self.assertEqual(cycle.grace_started, 1.)
        self.assertFalse(cycle.detection_enabled(1.29))
        cycle.update([.2, 0, 1], [.2, 0, 0], 1.29, started=True)
        self.assertEqual(cycle.phase, 'coast')
        self.assertTrue(cycle.detection_enabled(1.31))
        # A new onset wins even if speed reaches the stop threshold this sample.
        cycle.update([.2, 0, 1], [.02, 0, 0], 1.31, started=True)
        self.assertEqual(cycle.phase, 'contact')
        self.assertIsNone(cycle.grace_started)
        cycle.update([.4, 0, 1], [.2, 0, 0], 2., released=True)
        self.assertEqual(cycle.grace_started, 2.)
        self.assertFalse(cycle.detection_enabled(2.29))
        self.assertTrue(cycle.detection_enabled(2.31))

    def test_release_grace_low_speed_capture_keeps_remaining_timer(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .3, 'release')
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [.2, 0, 0], .1, started=True)
        cycle.update([.2, 0, 1], [.02, 0, 0], 1., released=True)
        self.assertEqual(cycle.phase, 'grace')
        self.assertFalse(cycle.level)
        np.testing.assert_allclose(cycle.hold_position, [.2, 0, 1])
        cycle.update([.2, 0, 1], [.04, 0, 0], 1.31)
        self.assertEqual(cycle.phase, 'ready')  # No repeated stationary dwell.

    def test_zero_release_grace_and_late_capture(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, 0., 'release')
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [.2, 0, 0], .1, started=True)
        cycle.update([0, 0, 1], [.2, 0, 0], 1., released=True)
        self.assertTrue(cycle.detection_enabled(1.))
        cycle.update([.2, 0, 1.2], [.02, 0, 0], 1.1)
        self.assertEqual(cycle.phase, 'ready')
        np.testing.assert_allclose(cycle.hold_position, [.2, 0, 1])

    def test_position_coast_requires_release_and_full_xy_speed_below_threshold(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .5, coast_command_mode='position')
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [0, 0, 0], .1, started=True)
        cycle.update([0, 0, 1], [0, 0, 0], 1.)
        self.assertEqual(cycle.phase, 'contact')
        cycle.update([.2, .3, 1], [-.2, 0, 0], 2., released=True)
        self.assertEqual(cycle.phase, 'coast')
        cycle.update([.2, .3, 1], [.025, .025, 0], 3.)
        self.assertEqual(cycle.phase, 'coast')
        cycle.update([.4, .5, 1.2], [.02, 0, .2], 4.)
        self.assertEqual(cycle.phase, 'grace')
        np.testing.assert_allclose(cycle.hold_position, [.4, .5, 1])
        cycle.update([.7, .8, 1], [0, 0, 0], 4.49, started=True)
        self.assertEqual(cycle.phase, 'grace')
        cycle.update([.7, .8, 1], [0, 0, 0], 4.5, started=True)
        self.assertEqual(cycle.phase, 'prepare')

    def test_orientation_stop_uses_signed_projection_and_ignores_lateral_speed(self):
        for direction in ([1, 0], [0, -1], [3, 4]):
            d = np.asarray(direction, dtype=float) / np.linalg.norm(direction)
            lateral = np.array([-d[1], d[0]]) * .2
            for final_speed in (.02, -.2):
                with self.subTest(direction=direction, final_speed=final_speed):
                    cycle = LevelCoastCycle([0, 0, 1], .03, .5)
                    cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
                    cycle.update([0, 0, 1], [0, 0, 0], .1, started=True,
                                 interaction_direction=direction, interaction_direction_source='test_force')
                    cycle.update([0, 0, 1], [*d * .04 + lateral, 0], 1, released=True)
                    self.assertEqual(cycle.phase, 'coast')
                    velocity = [*(d * final_speed + lateral), 0]
                    cycle.update([.2, .3, 1], velocity, 1.1)
                    self.assertEqual(cycle.phase, 'grace')
                    self.assertEqual(cycle.grace_started, 1.1)
                    status = cycle.stop_status(velocity)
                    self.assertAlmostEqual(status['interaction_velocity_m_s'], final_speed)
                    self.assertEqual(status['stop_speed_metric'], 'interaction_projection')
                    np.testing.assert_allclose(cycle.hold_position, [.2, .3, 1])

    def test_direction_stays_fixed_until_accepted_coast_preemption(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .1, 'release')
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [.2, 0, 0], .1, started=True)
        cycle.update([0, 0, 1], [.1, .4, 0], 1, released=True,
                     interaction_direction=[0, 1])
        cycle.update([0, 0, 1], [.1, .4, 0], 1.05, started=True,
                     interaction_direction=[0, -1])  # Grace has not expired.
        np.testing.assert_allclose(cycle.interaction_direction_xy, [1, 0])
        cycle.update([0, 0, 1], [.2, -.2, 0], 1.2, started=True,
                     interaction_direction=[0, -3], interaction_direction_source='new_force')
        self.assertEqual(cycle.phase, 'contact')
        np.testing.assert_allclose(cycle.interaction_direction_xy, [0, -1])
        cycle.update([0, 0, 1], [.2, -.05, 0], 2, released=True)
        self.assertEqual(cycle.phase, 'coast')
        cycle.update([0, 0, 1], [.2, -.02, 0], 2.02)
        self.assertEqual(cycle.phase, 'grace')
        self.assertEqual(cycle.grace_started, 2)

    def test_missing_direction_uses_full_speed_without_inventing_an_axis(self):
        cycle = LevelCoastCycle([0, 0, 1], .03, .1)
        cycle.update([0, 0, 1], [0, 0, 0], 0, armed=True)
        cycle.update([0, 0, 1], [0, 0, 0], .1, started=True, interaction_direction=[0, 0, 1])
        cycle.update([0, 0, 1], [.1, .2, 0], .2, released=True)
        self.assertEqual(cycle.phase, 'coast')
        self.assertIsNone(cycle.interaction_direction_xy)
        self.assertEqual(cycle.stop_status([.1, .2, 0])['stop_speed_metric'], 'xy_norm_no_direction')
        cycle.update([0, 0, 1], [.01, .01, 0], .3)
        self.assertEqual(cycle.phase, 'grace')

    def test_velocity_release_requires_continuous_evidence(self):
        detector = VelocityContactDetector(**validate_level_coast(
            configuration('vel'), sensor_available=False)['velocity'])
        self.assertEqual(detector.update(0, 0, True), (False, False))
        detector.update(.2, .01, True)
        self.assertEqual(detector.update(.2, .03, True), (True, False))
        self.assertEqual(detector.update(.02, .04, True), (False, False))
        self.assertEqual(detector.update(.02, .30, True), (False, False))
        self.assertEqual(detector.update(.02, .32, True), (False, True))

    def test_preflight_rejects_conflicting_authority_missing_sensor_and_bad_thresholds(self):
        variants = [
            ('firmware', lambda c: c['wrench_interaction']['firmware_auto_brake'].update(enabled=True)),
            ('shadow', lambda c: c['wrench_interaction'].update(shadow_mode=True)),
            ('threshold', lambda c: c['level_coast'].update(stop_speed_m_s=float('nan'))),
            ('duration', lambda c: c.update(duration=-1)),
            ('grace', lambda c: c.update(grace_time=-1)),
            ('grace_start', lambda c: c['level_coast'].update(grace_start='unknown')),
            ('follow_yaw', lambda c: c['level_coast'].update(follow_yaw='false')),
            ('yaw_rate_damping', lambda c: c['level_coast'].update(yaw_rate_damping='true')),
            ('yaw_deadband', lambda c: c['level_coast'].update(yaw_rate_deadband_deg_s=-1)),
            ('yaw_deadband_nan', lambda c: c['level_coast'].update(yaw_rate_deadband_deg_s=float('nan'))),
            ('yaw_conflict', lambda c: c['level_coast'].update(yaw_rate_damping=True, follow_yaw=True)),
            ('detection_method', lambda c: c.update(detection_method='unknown')),
            ('old_pipeline_name', lambda c: c.update(detection_method='momentum_impulse')),
            ('old_detector_key', lambda c: c['level_coast'].update(detector='model')),
        ]
        for name, mutate in variants:
            with self.subTest(name=name):
                config = configuration()
                mutate(config)
                with self.assertRaises(ValueError):
                    validate_level_coast(config, sensor_available=True)
        control = Controller.__new__(Controller)
        control.args = SimpleNamespace(calibrate=False, sense=False)
        control.mission = {'Interaction': {'config': configuration()}}
        with self.assertRaisesRegex(ValueError, '--sense'):
            control.prepare_firmware_auto_brake()
        control.args.sense = True
        control.prepare_firmware_auto_brake()
        self.assertFalse(control.firmware_auto_brake_enabled)


class LevelCoastLoopTests(unittest.TestCase):
    def test_preheat_waits_for_stable_hover_then_retries_before_any_contact(self):
        control, commands, phases, end = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            duration=.45, warmup_timeouts=1, speed_fn=lambda t: 0.,
            yaw_rate_fn=lambda t: 18. if t < -.16 else 0.,
            vicon_velocity_fn=lambda t: [0., 0., .15 if t < -.05 else 0.],
            vicon_unavailable_fn=lambda t: .04 <= t < .07,
            pressed_fn=lambda t: .10 <= t < .22 or .33 <= t < .41 or .90 <= t < .99)
        stages = control.admittance_stages
        self.assertEqual([s for _, s in stages], ['standby', 'standby', 'begin', 'release', 'close'])
        self.assertGreaterEqual(stages[0][0], .27)
        self.assertGreaterEqual(stages[1][0] - stages[0][0], .30)
        self.assertGreaterEqual(stages[2][0], .90)
        self.assertEqual(phases[0]['phase'], 'ready')
        self.assertGreaterEqual(end, stages[1][0] + .45)
        self.assertTrue(all(name == 'send_position_setpoint' and args[:3] == (0., 0., 1.)
                            for t, name, args in commands if t < .90))
        events = [call.args[0] for call in control._log_event.call_args_list]
        self.assertEqual(events.count('Level Coast Admittance Warmup'), 2)
        self.assertEqual(events.count('Level Coast Admittance Aborted'), 1)
        self.assertLess(events.index('Level Coast Admittance Ready'), events.index('Level Coast Started'))
        self.assertLess(events.index('Level Coast Started'), events.index('Level Coast Detection Rearmed'))

    def test_no_preheat_from_onboard_hover_with_lost_vicon(self):
        control, _, phases, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            fault='vicon_timeout', vicon_unavailable_fn=lambda t: True)
        self.assertEqual([s for _, s in control.admittance_stages], ['close'])
        self.assertEqual(phases, [])

    def test_subthreshold_push_holds_until_release_then_brakes_with_locked_axis(self):
        for estimator in ('detect', 'release', 'never'):
            with self.subTest(estimator=estimator):
                control, commands, phases, _ = self.run_scenario(
                    'model', command_mode='admittance', coast_command_mode='scurve',
                    estimator_switch_at=estimator, grace_start='release', grace_time=0.,
                    force_direction_fn=lambda _: [0., 1., 0.],
                    position_fn=lambda t: [0., .25 if t > .10 else 0., 1.],
                    pressed_fn=lambda t: .08 <= t < .16, yield_results=[False])
                contact, = [p for p in phases if p['phase'] == 'contact']
                released, = [p for p in phases if p['previous'] == 'contact']
                self.assertEqual(released['command_mode'], 'firmware_scurve')
                self.assertFalse(released['fc_kid_yielded'])
                for p in (contact, released):
                    self.assertEqual(p['fc_kid_axis_code'], 9001)
                    self.assertEqual(p['interaction_direction_xy'], [0., 1.])
                release_time, = [t for t, stage in control.admittance_stages if stage == 'release']
                (dispatch, _), = control.curve_clock['releases']
                self.assertEqual(dispatch, release_time)
                during = [args[:3] for t, name, args in commands
                          if .11 <= t < release_time and name == 'send_position_setpoint']
                self.assertTrue(during)
                self.assertTrue(all(target == (0., 0., 1.) for target in during))
                self.assertEqual(control.curve_clock['requested'], 2)

    def test_each_release_keeps_its_own_direction_and_yield_outcome(self):
        control, _, phases, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            grace_start='release', grace_time=.03, yield_results=[False, True],
            force_direction_fn=lambda t: [0., 1., 0.] if t < .2 else [-1., 0., 0.],
            pressed_fn=lambda t: .08 <= t < .16 or .26 <= t < .34)
        releases = [p for p in phases if p['previous'] == 'contact']
        self.assertEqual([p['phase'] for p in releases], ['coast', 'coast'])
        self.assertEqual([p['fc_kid_axis_code'] for p in releases], [9001, 18001])
        self.assertEqual([p['fc_kid_yielded'] for p in releases], [False, True])
        self.assertEqual(len(control.curve_clock['releases']), 2)

    def test_subthreshold_release_honors_disabled_coast_and_low_speed_refusal(self):
        for enabled in (False, True):
            with self.subTest(coasting_enabled=enabled):
                control, _, phases, _ = self.run_scenario(
                    'model', command_mode='admittance', coast_command_mode='scurve',
                    coasting_enabled=enabled, release_rejection=(7, 4),
                    grace_start='release', grace_time=0., speed_fn=lambda t: .001,
                    force_direction_fn=lambda _: [0., 1., 0.],
                    pressed_fn=lambda t: .08 <= t < .16, yield_results=[False])
                release, = [p for p in phases if p['previous'] == 'contact']
                self.assertEqual(release['command_mode'], 'position_hold')
                self.assertFalse(release['fc_kid_yielded'])
                self.assertEqual(release['fc_kid_axis_code'], 9001)
                self.assertEqual(len(control.curve_clock['releases']), int(enabled))
                if not enabled:
                    self.assertEqual(release['hold_position_m'], [0., 0., 1.])
                events = [call.args[0] for call in control._log_event.call_args_list]
                self.assertEqual(events.count('Level Coast S-Curve Skipped'), int(enabled))

    def test_subthreshold_release_waits_for_estimator_ack(self):
        control, _, _, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            estimator_switch_at='release', estimator_delay_s=.05,
            force_direction_fn=lambda _: [0., 1., 0.],
            pressed_fn=lambda t: .08 <= t < .16, yield_results=[False])
        released, = [t for t, stage in control.admittance_stages if stage == 'release']
        self.assertEqual(len(control.curve_clock['releases']), 1)
        self.assertGreaterEqual(control.curve_clock['releases'][0][0], released + .05)

    def test_xy_admittance_changes_axis_after_release(self):
        control, _, _, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            grace_start='release', grace_time=.03, scurve_completion_s=.30,
            force_direction_fn=lambda t: [-1., 0., 0.] if t < .20 else [0., -1., 0.],
            pressed_fn=lambda t: .08 <= t < .16 or .26 <= t < .34)
        self.assertEqual([event for _, event in control.admittance_stages],
                         ['standby', 'begin', 'release', 'begin', 'release', 'close'])
        self.assertEqual(control.admittance_codes, [18001, 27001])
        self.assertEqual(len(control.curve_clock['releases']), 2)

    def test_admittance_releases_roll_before_scurve_and_accepts_another_push(self):
        control, _, phases, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            grace_start='release', grace_time=.03, scurve_completion_s=.30,
            force_direction_fn=lambda _: [0., 1., 0.],
            pressed_fn=lambda t: .08 <= t < .16 or .26 <= t < .34)
        stages = control.admittance_stages
        self.assertEqual([event for _, event in stages],
                         ['standby', 'begin', 'release', 'begin', 'release', 'close'])
        self.assertEqual(len(control.curve_clock['releases']), 2)
        self.assertTrue(any(p['coast_preempted'] for p in phases))
        for release_time, (dispatch_time, _) in zip(
                [t for t, stage in stages if stage == 'release'],
                control.curve_clock['releases'], strict=True):
            self.assertLessEqual(release_time, dispatch_time)

    def test_mixer_abort_before_yield_and_fallback_both_keep_hold(self):
        control, commands, phases, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            grace_start='release', grace_time=.03, scurve_completion_s=.30,
            force_direction_fn=lambda _: [0., 1., 0.],
            pressed_fn=lambda t: .08 <= t < .16 or .26 <= t < .34,
            mixer_abort=True)
        self.assertEqual(len(control.admittance_codes), 1)
        self.assertEqual(len(control.curve_clock['releases']), 0)
        self.assertEqual([p['phase'] for p in phases].count('contact'), 1)
        events = [c.args[0] for c in control._log_event.call_args_list]
        self.assertEqual(events.count('Level Coast Admittance Aborted'), 1)
        self.assertIn('Level Coast Duration Completed', events)
        self.assertTrue(any(.11 < t < .15 and name == 'send_position_setpoint'
                            for t,name,_ in commands))

    def test_mixer_abort_restores_kid_only_for_a_new_push_after_standby(self):
        control, _, phases, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            grace_start='release', grace_time=.03, scurve_completion_s=.18,
            duration=1.6, speed_fn=lambda t: 0.,
            force_direction_fn=lambda _: [0., 1., 0.],
            pressed_fn=lambda t: .08 <= t < .16 or 1.1 <= t < 1.25,
            mixer_abort=True)
        self.assertEqual(control.admittance_codes, [9001, 9001])
        self.assertEqual(len(control.curve_clock['releases']), 1)
        events = [c.args[0] for c in control._log_event.call_args_list]
        for label in ('Aborted', 'Rewarming', 'Restored'):
            self.assertEqual(events.count('Level Coast Admittance ' + label), 1)
        self.assertEqual([p['command_mode'] for p in phases if p['phase'] == 'contact'],
                         ['firmware_admittance', 'firmware_admittance'])

    def test_unconfirmed_admittance_release_prevents_scurve_dispatch(self):
        control, _, _, _ = self.run_scenario(
            'model', command_mode='admittance', coast_command_mode='scurve',
            curve_fault='admittance_release',
            force_direction_fn=lambda _: [0., 1., 0.],
            pressed_fn=lambda t: .08 <= t < .16)
        self.assertEqual(control.curve_clock['releases'], [])
        self.assertEqual([event for _, event in control.admittance_stages],
                         ['standby', 'begin', 'release', 'close'])

    def test_initial_motion_only_before_first_contact_for_all_detectors(self):
        for detector in ('model','potentiometer','vel'):
            with self.subTest(detector=detector):
                control,commands,phases,_=self.run_scenario(detector,
                    command_mode='orientation',coasting_enabled=False,
                    initial_motion_options=dict(enabled=True,ramp_s=.05,max_distance_m=.02),
                    grace_start='release',grace_time=.03,
                    pressed_fn=lambda t:.08<=t<.16 or .4<=t<.48,
                    speed_fn=lambda t:.12 if .08<=t<.16 or .4<=t<.48 else 0.)
                events=control._log_event.call_args_list
                motion_started=[c for c in events if c.args[0]=='Level Coast Initial Motion Started']
                motion_finished=[c for c in events if c.args[0]=='Level Coast Initial Motion Finished']
                self.assertEqual(len(motion_started),1)
                self.assertEqual(len(motion_finished),1)
                self.assertEqual(motion_finished[0].args[1]['initial_motion_finished_reason'],'first_contact')
                contacts=[p for p in phases if p['phase']=='contact']
                self.assertEqual(len(contacts),2)
                before=[args for t,name,args in commands if t<contacts[0]['elapsed_s']-1e-6 and name=='send_position_setpoint']
                self.assertGreater(max(a[1] for a in before),0.)
                np.testing.assert_allclose([a[0] for a in before],0.)
                np.testing.assert_allclose([a[2] for a in before],1.)
                rows=control.log_manager.groups['wrench_observer']
                first_contact=next(i for i,r in enumerate(rows) if r['phase']=='contact')
                self.assertTrue(all(r['initial_motion_state']=='finished' for r in rows[first_contact:]))
                self.assertFalse(any(p['phase']=='capture' for p in phases))

    def test_initial_motion_does_not_restart_after_completed_capture(self):
        control,commands,phases,_=self.run_scenario('model',duration=1.6,
            command_mode='position',coast_command_mode='position',handoff_options={},
            initial_motion_options=dict(enabled=True,ramp_s=.05),
            grace_start='release',grace_time=.03,
            pressed_fn=lambda t:.08<=t<.16 or .9<=t<.98,
            speed_fn=lambda t:.12 if .08<=t<.27 or .9<=t<1.09 else 0.)
        self.assertTrue(any(p['previous']=='capture' and p['phase']=='ready' for p in phases))
        self.assertEqual(sum(c.args[0]=='Level Coast Initial Motion Started' for c in control._log_event.call_args_list),1)
        rows=control.log_manager.groups['wrench_observer']
        contact=next(i for i,r in enumerate(rows) if r['phase']=='contact')
        self.assertTrue(all(r['initial_motion_state']=='finished' for r in rows[contact:]))

    def test_initial_motion_reaches_limit_then_holds_without_contact(self):
        control,commands,_,_=self.run_scenario('model',
            initial_motion_options=dict(enabled=True,ramp_s=.02,max_distance_m=.0006),
            pressed_fn=lambda t:False,speed_fn=lambda t:0.,yaw_fn=lambda t:90.)
        targets=[args for _,name,args in commands if name=='send_position_setpoint']
        self.assertTrue(targets)
        self.assertAlmostEqual(targets[-1][1],.0006)
        self.assertTrue(all(0.<=p[1]<=.0006+1e-12 for p in targets))
        np.testing.assert_allclose([p[0] for p in targets],0.)
        finished=[c for c in control._log_event.call_args_list if c.args[0]=='Level Coast Initial Motion Finished']
        self.assertEqual(len(finished),1)
        self.assertEqual(finished[0].args[1]['initial_motion_finished_reason'],'max_distance')

    def test_initial_motion_preserves_state_motor_boundary_and_battery_abort(self):
        for fault in ('state','motor','boundary','battery'):
            with self.subTest(fault=fault):
                control,*_=self.run_scenario('model',fault=fault,
                    initial_motion_options={'enabled':True},pressed_fn=lambda t:False,
                    speed_fn=lambda t:0.)
                self.assertFalse(control._pid_15state_control_active)

    def test_smooth_hover_switch_off_freezes_current_xy_for_all_release_modes(self):
        for push in ('position', 'orientation'):
            for coast in ('position', 'orientation', 'scurve'):
                for common_capture in (True, False):
                    with self.subTest(push=push, coast=coast, common_capture=common_capture):
                        control, commands, phases, _ = self.run_scenario(
                            command_mode=push, coast_command_mode=coast,
                            smooth_hover_transition=False,
                            handoff_options={'enabled': common_capture},
                            grace_start='release', grace_time=.1,
                            pressed_fn=lambda t: .08 <= t < .16,
                            speed_fn=lambda t: .12 if .08 <= t < .3 else .02)
                        held = next(p for p in phases
                                    if p['previous'] in ('contact', 'coast')
                                    and p['phase'] in ('grace', 'ready'))
                        expected = [held['elapsed_s']/10, 0., 1.]
                        np.testing.assert_allclose(held['hold_position_m'], expected)
                        after = [(name, args) for t, name, args in commands
                                 if t >= held['elapsed_s'] - 1e-6]
                        self.assertTrue(after)
                        for name, args in after:
                            self.assertEqual(name, 'send_position_setpoint')
                            np.testing.assert_allclose(args[:3], expected)
                        rows = control.log_manager.groups['wrench_observer']
                        self.assertFalse(any(p['phase'] == 'capture' for p in phases))
                        self.assertFalse(any(r.get('position_capture_projected') for r in rows))
                        self.assertFalse(any(k.startswith('position_handoff_') for r in rows for k in r))
                        logged = next(c for c in control.log_manager.groups['configs']
                                      if 'smooth_hover_transition' in c)
                        self.assertIs(logged['smooth_hover_transition'], False)

    def test_smooth_hover_switch_does_not_change_no_coasting_direct_hold(self):
        for enabled in (True, False):
            for coast in ('position', 'orientation', 'scurve'):
                with self.subTest(enabled=enabled, coast=coast):
                    control, commands, phases, _ = self.run_scenario(
                        command_mode='position', coast_command_mode=coast,
                        smooth_hover_transition=enabled, coasting_enabled=False,
                        handoff_options={'enabled': True},
                        pressed_fn=lambda t: .08 <= t < .16)
                    release = next(p for p in phases if p['released'])
                    np.testing.assert_allclose(release['hold_position_m'],
                                               [release['elapsed_s']/10, 0., 1.])
                    self.assertFalse(any(p['phase'] in ('coast', 'capture') for p in phases))
                    if coast == 'scurve':
                        self.assertFalse(control.curve_clock['releases'])

    def test_common_capture_and_compensated_hold_for_all_three_coasts_and_detectors(self):
        for detector in ('potentiometer','model','vel'):
            for push in ('position','orientation'):
                for coast in ('position','orientation','scurve'):
                    with self.subTest(detector=detector,push=push,coast=coast):
                        control,commands,phases,_=self.run_scenario(detector,
                            command_mode=push,coast_command_mode=coast,duration=1.2,
                            handoff_options={},grace_start='release',grace_time=.1,
                            pressed_fn=lambda t:.08<=t<.16,
                            velocity_fn=lambda t:[.12 if .08<=t<.16 else .055 if t>=.3 else 0.,0.,0.],
                            vicon_velocity_fn=lambda t:[.12 if .08<=t<.27 else 0.,0.,0.],
                            position_fn=lambda t:[.12*max(0., min(t,.27)-.08),0.,1.],
                            estimator_delay_s=.02)
                        capture=next(p for p in phases if p['phase']=='capture')
                        complete=next(p for p in phases if p['previous']=='capture' and p['phase']=='ready')
                        self.assertEqual(capture['command_mode'],'position_capture')
                        self.assertEqual(complete['command_mode'],'position_hold')
                        self.assertGreaterEqual(complete['elapsed_s']-capture['elapsed_s'],.34)
                        events=control._log_event.call_args_list
                        completed=next(c.args[1] for c in events if c.args[0]=='Level Coast Position Capture Completed')
                        self.assertAlmostEqual(completed['position_handoff_velocity_bias_m_s'][0],.055)
                        self.assertNotEqual(completed['position_handoff_anchor_m'],completed['position_handoff_command_m'])
                        if coast=='scurve':
                            begin=control.curve_clock['releases'][0][0]
                            self.assertFalse(any(begin<t<begin+.12-1e-6 for t,_,_ in commands))
                            first=next(i for i,c in enumerate(commands) if c[0]>=capture['elapsed_s']-1e-6)
                            self.assertEqual(control.command_estimators[first],3)
                            restore=next(t for t,v in control.curve_clock['requests'] if v==2 and t>=capture['elapsed_s']-1e-6)
                            self.assertGreaterEqual(restore,commands[first][0])

    def test_position_scurve_waits_for_vicon_settle_before_restoring_estimator(self):
        motion_stops_at = .55
        estimator_delay = .02

        def vicon_velocity(t):
            return [.12 if .08 <= t < motion_stops_at else 0., 0., 0.]

        control, commands, phases, _ = self.run_scenario(
            'model', command_mode='position', coast_command_mode='scurve',
            duration=1.5, handoff_options={}, grace_start='release',
            pressed_fn=lambda t: .08 <= t < .16, speed_fn=lambda t: vicon_velocity(t)[0],
            vicon_velocity_fn=vicon_velocity, estimator_switch_at='detect',
            position_fn=lambda t: [.12*max(0., min(t,motion_stops_at)-.08), 0., 1.],
            estimator_delay_s=estimator_delay,
        )
        capture = next(p for p in phases if p['phase'] == 'capture')
        restore = next(t for t, estimator in control.curve_clock['requests'] if estimator == 2)
        complete = next(p for p in phases if p['previous'] == 'capture' and p['phase'] == 'ready')
        self.assertLess(capture['elapsed_s'], motion_stops_at)
        self.assertGreaterEqual(restore + 1e-6, motion_stops_at + .10)
        self.assertGreaterEqual(complete['elapsed_s'] + 1e-6, restore + estimator_delay + .20)
        capture_commands = [
            estimator for (t, name, _), estimator in zip(commands, control.command_estimators)
            if capture['elapsed_s'] - 1e-6 <= t <= restore and name == 'send_position_setpoint'
        ]
        self.assertTrue(capture_commands)
        self.assertEqual(set(capture_commands), {3})
        events = [call.args for call in control._log_event.call_args_list]
        before_switch = next(d for _, d in events
                             if d.get('reason') == 'position_capture_settled_on_estimator_3')
        after_switch = next(d for name, d in events if name == 'Level Coast Position Capture Completed')
        self.assertEqual(after_switch['position_handoff_anchor_m'], before_switch['hold_position_m'])

    def test_position_scurve_hands_off_on_vicon_reversal_using_locked_release_direction(self):
        reversal_at = .45
        estimator_delay = .03
        control, commands, phases, _ = self.run_scenario(
            'model', command_mode='position', coast_command_mode='scurve',
            duration=.8, handoff_options={}, grace_start='release', grace_time=0.,
            pressed_fn=lambda t: .08 <= t < .16,
            speed_fn=lambda t: .12 if t >= .08 else 0.,
            force_direction_fn=lambda t: [-1., 0., 0.],
            vicon_velocity_fn=lambda t: [.12 if t < reversal_at else -.06, 0., 0.],
            position_fn=lambda t: [.12*min(t, reversal_at)-.06*max(0., t-reversal_at), 0., 1.],
            estimator_switch_at='detect', estimator_delay_s=estimator_delay,
        )
        capture = next(p for p in phases if p['phase'] == 'capture')
        self.assertLess(capture['elapsed_s'], reversal_at)
        self.assertEqual(capture['interaction_direction_xy'], [-1., 0.])
        restore = next(t for t, estimator in control.curve_clock['requests'] if estimator == 2)
        self.assertAlmostEqual(restore, reversal_at)
        self.assertTrue(any(t == restore and name == 'send_position_setpoint'
                            for t, name, _ in commands))
        complete = next(p for p in phases if p['previous'] == 'capture' and p['phase'] == 'ready')
        self.assertGreater(complete['elapsed_s'], restore + estimator_delay)
        self.assertLess(complete['elapsed_s'], restore + estimator_delay + .05)
        events = [call.args for call in control._log_event.call_args_list]
        started = next(d for name, d in events if name == 'Level Coast Position Capture Started')
        self.assertEqual(started['capture_direction_xy'], [1., 0.])
        reversal = next(d for _, d in events if d.get('reason') == 'position_capture_reverse_handoff')
        self.assertAlmostEqual(reversal['forward_speed_m_s'], -.06)
        np.testing.assert_allclose(complete['hold_position_m'], [.12*reversal_at, 0., 1.])

    def test_new_contact_preempts_capture_and_discards_anchor_for_every_coast(self):
        for coast in ('position','orientation','scurve'):
            control,commands,phases,_=self.run_scenario(coast_command_mode=coast,
                command_mode='position',handoff_options={},duration=1.4,
                grace_start='release',grace_time=.03,
                pressed_fn=lambda t:.08<=t<.16 or .4<=t<.48,
                speed_fn=lambda t:.12 if .08<=t<.27 or .4<=t<.59 else 0.,
                position_fn=lambda t:[.12*(max(0., min(t,.27)-.08)+max(0., min(t,.59)-.4)),0.,1.])
            self.assertTrue(any(p['previous']=='capture' and p['phase']=='contact' for p in phases))
            starts=[c for c in control._log_event.call_args_list if c.args[0]=='Level Coast Position Capture Started']
            self.assertEqual(len(starts),2)
            completed=[c for c in control._log_event.call_args_list if c.args[0]=='Level Coast Position Capture Completed']
            self.assertEqual(len(completed),1)

    def test_new_capture_keeps_existing_failure_and_boundary_paths(self):
        for coast in ('position','orientation','scurve'):
            for fault in ('vicon','state','motor','battery','boundary'):
                with self.subTest(coast=coast,fault=fault):
                    control,*_=self.run_scenario(coast_command_mode=coast,command_mode='position',
                        handoff_options={},fault=fault,pressed_fn=lambda t:.08<=t<.16)
                    self.assertFalse(control._pid_15state_control_active)

    def test_capture_cannot_keep_sending_when_duplicate_state_expires(self):
        for coast in ('position','orientation','scurve'):
            control,*_=self.run_scenario(coast_command_mode=coast,handoff_options={},
                fault='capture_age',pressed_fn=lambda t:.08<=t<.16,
                speed_fn=lambda t:.12 if .08<=t<.20 else 0.)
            self.assertFalse(control._pid_15state_control_active)

    def test_scurve_endpoint_keeps_ownership_while_waiting_for_fresh_command(self):
        from Interaction.position_handoff import (
            incoming_attitude_command, FreshAttitudeCommandUnavailable)
        timing = {}

        def command(logs, state_time, now, max_age, **kwargs):
            t = round(now-1000., 6)
            timing.setdefault('first', t)
            if t < timing['first']+.06-1e-6:
                raise FreshAttitudeCommandUnavailable('test command packet older than 50 ms')
            timing.setdefault('ready', t)
            return incoming_attitude_command(logs, state_time, now, max_age, **kwargs)

        with patch('Interaction.level_coast.incoming_attitude_command', side_effect=command):
            control, commands, phases, _ = self.run_scenario(
                coast_command_mode='scurve', command_mode='position',
                handoff_options={}, duration=1.2,
                pressed_fn=lambda t:.08<=t<.16,
                speed_fn=lambda t:.12 if .08<=t<.20 else 0.)
        self.assertFalse(any(timing['first']-1e-6<=t<timing['ready']-1e-6
                             for t,_,_ in commands))
        capture=next(p for p in phases if p['phase']=='capture')
        self.assertGreaterEqual(capture['elapsed_s'],timing['ready']-1e-6)
        restore=next(t for t,v in control.curve_clock['requests']
                     if v==2 and t>=timing['first'])
        self.assertGreaterEqual(restore,timing['ready']-1e-6)
        self.assertEqual(sum(c.args[0]=='Level Coast Capture Waiting For Command'
                             for c in control._log_event.call_args_list),1)

    def test_scurve_capture_command_wait_is_bounded(self):
        from Interaction.position_handoff import FreshAttitudeCommandUnavailable
        with patch('Interaction.level_coast.incoming_attitude_command',
                   side_effect=FreshAttitudeCommandUnavailable('test command missing')) as reader:
            with self.assertRaisesRegex(FreshAttitudeCommandUnavailable,'test command missing'):
                self.run_scenario(coast_command_mode='scurve',
                    command_mode='position', handoff_options={}, duration=1.2,
                    pressed_fn=lambda t:.08<=t<.16,
                    speed_fn=lambda t:.12 if .08<=t<.20 else 0.)
        waited=reader.call_args_list[-1].args[2]-reader.call_args_list[0].args[2]
        self.assertGreaterEqual(waited,.10-1e-6)
        self.assertLessEqual(waited,.12)

    def test_scurve_vicon_delay_keeps_firmware_in_control_until_fresh_capture(self):
        control, commands, phases, _ = self.run_scenario(
            coast_command_mode='scurve', command_mode='position', handoff_options={},
            duration=1.2, scurve_completion_s=.24, pressed_fn=lambda t: .08 <= t < .16,
            speed_fn=lambda t: .12 if .08 <= t < .20 else 0.,
            vicon_unavailable_fn=lambda t: .24 <= t < .46)
        capture = next(phase for phase in phases if phase['phase'] == 'capture')
        release_time = control.curve_clock['releases'][0][0]
        self.assertGreaterEqual(capture['elapsed_s'], .46 - 1e-6)
        self.assertFalse(any(release_time < t < .46 - 1e-6 for t, _, _ in commands))
        self.assertTrue(any(row.get('vicon_motion_unavailable')
                            for row in control.log_manager.groups['wrench_observer']))
        waits = [call.args[1] for call in control._log_event.call_args_list
                 if call.args[0] == 'Level Coast Capture Waiting For Vicon']
        self.assertEqual(len(waits), 1)
        self.assertEqual(waits[0]['control_owner'], 'firmware_endpoint_hold')

    def test_scurve_capture_vicon_wait_is_bounded(self):
        requested = []

        def unavailable(t):
            if t >= .24:
                requested.append(t)
                return True
            return False

        self.run_scenario(coast_command_mode='scurve', command_mode='position',
                          handoff_options={}, fault='vicon_timeout', duration=1.2,
                          pressed_fn=lambda t: .08 <= t < .16,
                          vicon_unavailable_fn=unavailable)
        self.assertGreaterEqual(requested[-1], .40)
        self.assertLessEqual(requested[-1], .45)

    def test_scurve_hold_defers_out_of_envelope_capture_without_ending_mission(self):
        for recovery_s in (.18, None):
            with self.subTest(recovery_s=recovery_s):
                timing = {}

                def command(logs, state_time, now, max_age, **kwargs):
                    t = now - 1000.
                    timing.setdefault('first', t)
                    if recovery_s is None or t < timing['first'] + recovery_s - 1e-6:
                        return [5.2467, .3623]  # Roll/pitch in the failed lb11 handoff.
                    timing.setdefault('ready', t)
                    return [0., 0.]

                with patch('Interaction.level_coast.incoming_attitude_command', side_effect=command):
                    control, commands, phases, _ = self.run_scenario(
                        coast_command_mode='scurve', command_mode='position',
                        handoff_options={}, duration=1.2,
                        pressed_fn=lambda t: .08 <= t < .16,
                        speed_fn=lambda t: .12 if .08 <= t < .20 else 0.)
                events = [(call.args[0], call.args[1]) for call in control._log_event.call_args_list]
                warning, = [data for name, data in events
                            if name == 'Level Coast Capture Waiting For Attitude Envelope']
                self.assertTrue(warning['warning_only'])
                self.assertAlmostEqual(warning['incoming_acceleration_m_s2'], .90, places=2)
                self.assertEqual(warning['max_brake_acceleration_m_s2'], .8)
                finish = timing.get('ready', float('inf'))
                self.assertFalse(any(timing['first'] - 1e-6 <= t < finish - 1e-6
                                     for t, _, _ in commands))
                self.assertFalse(any(value == 2 and timing['first'] - 1e-6 <= t < finish - 1e-6
                                     for t, value in control.curve_clock['requests']))
                self.assertEqual(sum(name == 'Level Coast Duration Completed' for name, _ in events), 1)
                captures = [phase for phase in phases if phase['phase'] == 'capture']
                if recovery_s is None:
                    self.assertEqual(captures, [])
                else:
                    self.assertGreaterEqual(captures[0]['elapsed_s'], finish - 1e-6)

    def test_new_contact_can_preempt_firmware_hold_while_attitude_is_out_of_envelope(self):
        timing = {}

        def command(logs, state_time, now, max_age, **kwargs):
            timing.setdefault('first', now - 1000.)
            return [5.25, .36]

        def pressed(t):
            return (.08 <= t < .16 or ('first' in timing
                    and timing['first'] + .02 <= t < timing['first'] + .12))

        with patch('Interaction.level_coast.incoming_attitude_command', side_effect=command):
            control, commands, phases, _ = self.run_scenario(
                coast_command_mode='scurve', command_mode='position', handoff_options={},
                duration=1.2, grace_start='release', grace_time=.02, pressed_fn=pressed,
                speed_fn=lambda t: .12 if pressed(t) else 0.)
        contact = next(phase for phase in phases
                       if phase['previous'] == 'coast' and phase['phase'] == 'contact')
        self.assertFalse(any(timing['first'] - 1e-6 <= t < contact['elapsed_s'] - 1e-6
                             for t, _, _ in commands))
        self.assertEqual(len(control.curve_clock['releases']), 2)

    def test_new_contact_preempts_scurve_capture_command_wait(self):
        from Interaction.position_handoff import (
            incoming_attitude_command, FreshAttitudeCommandUnavailable)
        timing = {}

        def command(logs, state_time, now, max_age, **kwargs):
            t=round(now-1000.,6)
            timing.setdefault('first',t)
            if t<timing['first']+.08-1e-6:
                raise FreshAttitudeCommandUnavailable('test short command gap')
            return incoming_attitude_command(logs,state_time,now,max_age,**kwargs)

        def pressed(t):
            return (.08<=t<.16 or ('first' in timing
                    and timing['first']+.02<=t<timing['first']+.10))

        with patch('Interaction.level_coast.incoming_attitude_command',side_effect=command):
            _,commands,phases,_=self.run_scenario(coast_command_mode='scurve',
                command_mode='position',handoff_options={},duration=1.2,
                grace_start='release',grace_time=.02,pressed_fn=pressed,
                speed_fn=lambda t:.12 if pressed(t) else 0.)
        contact=next(p for p in phases if p['previous']=='coast'
                     and p['phase']=='contact')
        self.assertLess(contact['elapsed_s'],timing['first']+.08)
        self.assertFalse(any(timing['first']-1e-6<=t<contact['elapsed_s']-1e-6
                             for t,_,_ in commands))

    def test_scurve_capture_wait_does_not_hide_invalid_command_values(self):
        with patch('Interaction.level_coast.incoming_attitude_command',
                   side_effect=ValueError('Position handoff command is not finite')):
            with self.assertRaisesRegex(ValueError,'not finite'):
                self.run_scenario(coast_command_mode='scurve',
                    command_mode='position', handoff_options={}, duration=1.2,
                    pressed_fn=lambda t:.08<=t<.16,
                    speed_fn=lambda t:.12 if .08<=t<.20 else 0.)

    def test_capture_refreshes_during_short_imu_pairing_gap(self):
        class Telemetry:
            config = {'max_sample_age_s': .1}
            diagnostics = {}
            gap_end = .68

            def __init__(self, config):
                pass

            def read(self, logs, state, now):
                t = round(now - 1000., 6)
                if .60 <= t < self.gap_end:
                    return None
                return dict(specific_force_body_m_s2=[0., 0., 9.81],
                            gyro_body_rad_s=[0., 0., 0.], imu_timestamp=state['time'])

        for coast in ('position', 'orientation', 'scurve'):
            with self.subTest(coast=coast), patch(
                    'Interaction.level_coast.SpecificForceTelemetry', Telemetry):
                control, commands, _, _ = self.run_scenario('model',
                    command_mode='position', coast_command_mode=coast,
                    handoff_options={}, duration=1.2,
                    duplicate_times=(.68,),
                    pressed_fn=lambda t: .1 <= t < .2,
                    speed_fn=lambda t: .12 if .1 <= t < .3 else 0.,
                    position_fn=lambda t: [.12*max(0., min(t,.3)-.1), 0., 1.],
                    force_config={'force_estimator': 'specific_force'})
                refreshed = [c.args[1] for c in control._log_event.call_args_list
                    if c.args[0] == 'Level Coast Capture Refreshed During IMU Wait']
                self.assertTrue(refreshed)
                self.assertTrue(any(.60 <= t < .68 for t, _, _ in commands))
                self.assertFalse(any(.60 <= round(r['time']-1000., 6) < .68
                    for r in control.log_manager.groups['wrench_observer']))
                self.assertTrue(any(r['position_handoff_complete']
                    for r in control.log_manager.groups['wrench_observer']
                    if 'position_handoff_complete' in r))

        # A prolonged detector outage must still abort instead of silently
        # disabling contact sensing or widening any command/state age limit.
        Telemetry.gap_end = .80
        with patch('Interaction.level_coast.SpecificForceTelemetry', Telemetry):
            with self.assertRaisesRegex(StaleLocalizationError,
                    'specific_force requires fresh synchronized MODEL_IMU'):
                self.run_scenario('model', command_mode='position',
                    coast_command_mode='scurve', handoff_options={}, duration=1.2,
                    pressed_fn=lambda t: .1 <= t < .2,
                    speed_fn=lambda t: .12 if .1 <= t < .3 else 0.,
                    force_config={'force_estimator': 'specific_force'})

    def test_stationary_rearm_uses_physical_motion_after_compensated_hover(self):
        for coast in ('position','orientation','scurve'):
            _,_,phases,_=self.run_scenario(coast_command_mode=coast,handoff_options={},
                duration=1.4,pressed_fn=lambda t:.08<=t<.16,
                velocity_fn=lambda t:[.12 if .08<=t<.16 else .055 if t>=.3 else 0.,0.,0.],
                vicon_velocity_fn=lambda t:[.12 if .08<=t<.27 else 0.,0.,0.])
            self.assertTrue(any(p['previous']=='grace' and p['phase']=='prepare' for p in phases))
            self.assertEqual(sum(p['phase']=='ready' for p in phases),2)

    def test_direct_hold_uses_detector_end_and_sends_fixed_position_in_same_sample(self):
        for detector in ('potentiometer', 'model', 'vel'):
            for contact in ('orientation', 'position'):
                for coast in ('orientation', 'position', 'scurve'):
                    with self.subTest(detector=detector, contact=contact, coast=coast), \
                            patch('Interaction.level_coast.PositionHandoff',
                                  side_effect=AssertionError('No coasting must not create a handoff')) as handoff:
                        control, commands, phases, _ = self.run_scenario(
                            detector, command_mode=contact, coast_command_mode=coast,
                            coasting_enabled=False, estimator_switch_at='detect',
                            handoff_options={'enabled': True},
                            pressed_fn=lambda t: .08 <= t < .16,
                            # Final speed is below velocity release (.08), but
                            # above coast stop (.03): the latter must not gate hold.
                            speed_fn=lambda t: 0. if t < .08 else .2 if t < .30 else .06)
                        hold = next(p for p in phases if p['previous'] == 'contact')
                        self.assertEqual(hold['phase'], 'grace')
                        self.assertTrue(hold['released'])
                        self.assertEqual(hold['command_mode'], 'position_hold')
                        self.assertGreater(hold['xy_speed_m_s'], .03)
                        handoff.assert_not_called()
                        self.assertFalse(any(p['phase'] in ('coast', 'capture') for p in phases))
                        held_at = hold['elapsed_s']
                        if detector == 'vel':
                            self.assertGreaterEqual(held_at, .31 - 1e-6)
                        else:
                            self.assertLess(held_at, .30)
                        expected = [held_at/10, 0., 1.]
                        np.testing.assert_allclose(hold['hold_position_m'], expected)
                        sent = [(t, name, args) for t, name, args in commands if t >= held_at]
                        self.assertTrue(sent)
                        self.assertAlmostEqual(sent[0][0], held_at)
                        for _, name, args in sent:
                            self.assertEqual(name, 'send_position_setpoint')
                            np.testing.assert_allclose(args[:3], expected)
                        rows = control.log_manager.groups['wrench_observer']
                        self.assertFalse(any(r['scurve_active'] or r['coasting_enabled'] for r in rows))
                        self.assertFalse(any(k.startswith('position_handoff_') for r in rows for k in r))
                        if coast == 'scurve':
                            self.assertEqual(control.curve_clock['releases'], [])
                            self.assertEqual([v for _, v in control.curve_clock['requests']], [3, 2])
                            self.assertEqual(control.curve_clock['closed'], 1)
                            self.assertFalse(control._firmware_brake_active)

    def test_direct_hold_does_not_wait_for_estimator_ack_or_contact_command_delay(self):
        for switch_at in ('detect', 'release'):
            with self.subTest(switch_at=switch_at):
                control, commands, phases, _ = self.run_scenario(
                    'model', coast_command_mode='scurve', coasting_enabled=False,
                    estimator_switch_at=switch_at, estimator_delay_s=.20,
                    ori_delay=.25, grace_time=1.,
                    pressed_fn=lambda t: .08 <= t < .16)
                onset = next(p for p in phases if p['phase'] == 'contact')
                hold = next(p for p in phases if p['previous'] == 'contact')
                self.assertLess(hold['elapsed_s'], onset['elapsed_s'] + .25)
                self.assertTrue(any(abs(t - hold['elapsed_s']) < 1e-6
                                    and name == 'send_position_setpoint'
                                    for t, name, _ in commands))
                self.assertFalse(any(name == 'send_zdistance_setpoint' for _, name, _ in commands))
                self.assertEqual(control.curve_clock['releases'], [])
                requests = control.curve_clock['requests']
                self.assertEqual([value for _, value in requests],
                                 [3, 2] if switch_at == 'detect' else [])
                if requests:
                    self.assertAlmostEqual(requests[-1][0], hold['elapsed_s'])

    def test_direct_hold_rearms_for_repeated_interactions(self):
        for detector in ('potentiometer', 'model', 'vel'):
            with self.subTest(detector=detector):
                control, _, phases, _ = self.run_scenario(
                    detector, coast_command_mode='scurve', coasting_enabled=False,
                    estimator_switch_at='detect', grace_start='release', grace_time=.05,
                    pressed_fn=lambda t: .08 <= t < .16 or .52 <= t < .60,
                    speed_fn=lambda t: .12 if .08 <= t < .16 or .52 <= t < .60 else 0.)
                holds = [p for p in phases if p['previous'] == 'contact']
                self.assertEqual(len(holds), 2)
                self.assertGreater(holds[1]['hold_position_m'][0], holds[0]['hold_position_m'][0])
                self.assertEqual(control.curve_clock['releases'], [])
                self.assertEqual([v for _, v in control.curve_clock['requests']], [3, 2, 3, 2])

    def test_direct_hold_preserves_abort_cleanup(self):
        for fault in ('state', 'battery', 'boundary', 'motor'):
            with self.subTest(fault=fault):
                control, *_ = self.run_scenario(
                    coast_command_mode='scurve', coasting_enabled=False,
                    estimator_switch_at='detect', fault=fault)
                self.assertEqual(control.curve_clock['releases'], [])
                self.assertEqual(control.curve_clock['closed'], 1)
                self.assertEqual(control.cf.param.set_value.call_args_list[-1].args,
                                 ('stabilizer.estimator', '2'))

    def test_scurve_estimator_switch_uses_selected_edge_and_confirms_before_dispatch(self):
        for switch_at in (None, 'release', 'detect'):
            for detector in ('potentiometer', 'model', 'vel'):
                for contact in ('orientation', 'position'):
                    with self.subTest(switch_at=switch_at, detector=detector, contact=contact):
                        control, commands, phases, _ = self.run_scenario(
                            detector, command_mode=contact, coast_command_mode='scurve',
                            estimator_switch_at=switch_at, estimator_delay_s=.04,
                            pressed_fn=lambda t: .08 <= t < .16,
                            velocity_fn=lambda t: [0. if .16 <= t < .20 else .12 if t >= .08 else 0., 0., 0.])
                        onset = next(p['elapsed_s'] for p in phases if p['phase'] == 'contact')
                        release = next(p['elapsed_s'] for p in phases if p['phase'] == 'coast')
                        requested = next(t for t, value in control.curve_clock['requests'] if value == 3)
                        self.assertAlmostEqual(requested, onset if switch_at == 'detect' else release)
                        dispatch = control.curve_clock['releases'][0][0]
                        self.assertGreaterEqual(dispatch + 1e-6, requested + .04)
                        self.assertGreaterEqual(dispatch, release)
                        if switch_at != 'detect':
                            contact_estimators = [value for (t, _, _), value in
                                zip(commands, control.command_estimators) if onset <= t < release]
                            self.assertTrue(contact_estimators)
                            self.assertEqual(set(contact_estimators), {2})
                        # The persisted observer stream identifies the selected policy.
                        self.assertEqual({r['estimator_switch_at'] for r in
                            control.log_manager.groups['wrench_observer']}, {switch_at or 'release'})

    def test_scurve_switch_edge_is_independent_of_position_command_delay(self):
        for switch_at in ('detect', 'release'):
            with self.subTest(switch_at=switch_at):
                control, _, phases, _ = self.run_scenario(coast_command_mode='scurve',
                    estimator_switch_at=switch_at, estimator_delay_s=.02, ori_delay=.25,
                    pressed_fn=lambda t: .08 <= t < .16)
                onset = next(p['elapsed_s'] for p in phases if p['phase'] == 'contact')
                release = next(p['elapsed_s'] for p in phases if p['phase'] == 'coast')
                self.assertLess(release, onset + .25)
                requested = next(t for t, value in control.curve_clock['requests'] if value == 3)
                self.assertAlmostEqual(requested, onset if switch_at == 'detect' else release)
                self.assertGreaterEqual(control.curve_clock['releases'][0][0] + 1e-6, onset + .25)

    def test_scurve_keeps_firmware_ownership_then_restores_estimator_before_position(self):
        for detector in ('potentiometer', 'model', 'vel'):
            for contact in ('orientation', 'position'):
                with self.subTest(detector=detector, contact=contact):
                    control, commands, phases, _ = self.run_scenario(
                        detector, command_mode=contact, coast_command_mode='scurve',
                        pressed_fn=lambda t: .08 <= t < .16,
                        speed_fn=lambda t: .12 if t >= .08 else 0.,
                        # VEL release uses a low sample, then velocity rises.
                        velocity_fn=(lambda t: [0. if .16 <= t < .20 else .12 if t >= .08 else 0., 0., 0.]),
                        estimator_delay_s=.02)
                    self.assertEqual(len(control.curve_clock['releases']), 1)
                    start = control.curve_clock['releases'][0][0]
                    # One final neutral packet is sent at release; no LL stream
                    # may cancel the FC plan before its terminal notice.
                    self.assertFalse(any(start < t < start + .14 - 1e-6 for t, _, _ in commands))
                    capture = next(p for p in phases if p['previous'] == 'coast' and p['phase'] == 'grace')
                    self.assertGreater(capture['stop_speed_value_m_s'], .03)
                    np.testing.assert_allclose(capture['hold_position_m'], [.25, .1, 1.])
                    self.assertEqual(capture['command_mode'], 'position_hold')
                    writes = [c.args for c in control.cf.param.set_value.call_args_list]
                    self.assertIn(('stabilizer.estimator', '3'), writes)
                    self.assertEqual(writes[-1], ('stabilizer.estimator', '2'))
                    self.assertEqual(control.curve_clock['closed'], 1)

    def test_scurve_release_grace_can_preempt_without_consuming_old_completion(self):
        for switch_at in ('release', 'detect'):
            with self.subTest(switch_at=switch_at):
                control, commands, phases, _ = self.run_scenario(coast_command_mode='scurve',
                    estimator_switch_at=switch_at, estimator_delay_s=.02,
                    grace_start='release', grace_time=.03, scurve_completion_s=.3,
                    pressed_fn=lambda t: .08 <= t < .16 or .25 <= t < .32)
                preemption = next(p for p in phases if p['coast_preempted'])
                identities = [(event['session_id'], event['sequence'])
                              for _, event in control.curve_clock['releases']]
                self.assertEqual(len(identities), 2)
                self.assertEqual(len(set(identities)), 2)
                requested = [value for _, value in control.curve_clock['requests']]
                self.assertEqual(requested, [3, 2, 3, 2] if switch_at == 'release' else [3, 2])
                onset = preemption['elapsed_s']
                release = next(p['elapsed_s'] for p in phases
                    if p['phase'] == 'coast' and p['elapsed_s'] > onset)
                in_contact = [value for (t, _, _), value in zip(commands, control.command_estimators)
                    if onset + .020001 <= t < release]
                self.assertTrue(in_contact)
                self.assertEqual(set(in_contact), {2 if switch_at == 'release' else 3})

    def test_scurve_abort_ack_failure_and_existing_safety_restore_default(self):
        for fault in ('state', 'battery', 'boundary', 'motor'):
            control, *_ = self.run_scenario(coast_command_mode='scurve', fault=fault)
            self.assertEqual(control.curve_clock['closed'], 1)
            self.assertEqual(control.cf.param.set_value.call_args_list[-1].args,
                             ('stabilizer.estimator', '2'))
        for curve_fault in ('release', 'abort'):
            control, *_ = self.run_scenario(coast_command_mode='scurve', curve_fault=curve_fault)
            self.assertEqual(control.curve_clock['closed'], 1)

    def test_never_keeps_estimator_two_through_curve_capture_and_cleanup(self):
        for handoff in (None, {'enabled': True, 'settle_dwell_s': .03}):
            with self.subTest(handoff=handoff):
                control, commands, phases, _ = self.run_scenario(
                    coast_command_mode='scurve', estimator_switch_at='never',
                    handoff_options=handoff, pressed_fn=lambda t: .08 <= t < .16,
                    speed_fn=lambda t: .12 if .08 <= t < .16 else .001)
                self.assertTrue(control.curve_clock['releases'])
                self.assertEqual(control.curve_clock['requests'], [])
                self.assertEqual(set(control.command_estimators), {2})
                control.cf.param.set_value.assert_not_called()
                self.assertFalse(any(c.args[0] == 'Level Coast Estimator Changed'
                                     for c in control._log_event.call_args_list))
                self.assertIn('ready', [p['phase'] for p in phases])

    def test_low_speed_refusal_sends_position_immediately_without_fake_completion(self):
        for switch_at in ('detect', 'release', 'never'):
            for handoff in (None, {'enabled': True, 'settle_dwell_s': .03}):
                with self.subTest(switch_at=switch_at, handoff=handoff):
                    control, commands, phases, _ = self.run_scenario(
                        coast_command_mode='scurve', estimator_switch_at=switch_at,
                        handoff_options=handoff, release_rejection=(7, 4),
                        pressed_fn=lambda t: .08 <= t < .16,
                        speed_fn=lambda t: .12 if .08 <= t < .16 else .001)
                    self.assertEqual(len(control.curve_clock['releases']), 1)
                    dispatched = control.curve_clock['releases'][0][0]
                    self.assertTrue(any(abs(t-dispatched) < 1e-6 and name == 'send_position_setpoint'
                                        for t, name, _ in commands))
                    self.assertFalse(any(c.args[0] == 'Level Coast S-Curve Completed'
                                         for c in control._log_event.call_args_list))
                    skipped = [c for c in control._log_event.call_args_list
                               if c.args[0] == 'Level Coast S-Curve Skipped']
                    self.assertEqual(len(skipped), 1)
                    self.assertTrue(any(p['command_mode'] == 'position_hold' and p['elapsed_s'] >= dispatched
                                        for p in phases))
                    if handoff is None:
                        held = next(p['hold_position_m'] for p in phases if p['elapsed_s'] >= dispatched)
                        np.testing.assert_allclose(held, [dispatched/10, 0., 1.])
                    if switch_at == 'never':
                        control.cf.param.set_value.assert_not_called()

    def test_low_speed_refusal_refreshes_state_after_waiting_for_ack(self):
        control, commands, phases, _ = self.run_scenario(
            coast_command_mode='scurve', estimator_switch_at='never',
            handoff_options={'enabled': True, 'settle_dwell_s': .03},
            release_rejection=(7, 4), release_rejection_delay_s=.08,
            pressed_fn=lambda t: .08 <= t < .16,
            speed_fn=lambda t: .12 if .08 <= t < .16 else .001)
        dispatched = control.curve_clock['releases'][0][0]
        capture = next(p for p in phases if p['phase'] == 'capture')
        self.assertAlmostEqual(capture['elapsed_s'], dispatched+.08)
        self.assertTrue(any(abs(t-dispatched-.08) < 1e-6 and name == 'send_position_setpoint'
                            for t, name, _ in commands))
        row = next(r for r in control.log_manager.groups['wrench_observer'] if r['phase'] == 'capture')
        self.assertAlmostEqual(row['state_time'], 1000.+dispatched+.08)

    def test_skipped_curves_rearm_for_later_interactions(self):
        control, _, phases, _ = self.run_scenario(
            coast_command_mode='scurve', estimator_switch_at='never',
            handoff_options={'enabled': True, 'settle_dwell_s': .03},
            release_rejection=(7, 4), grace_start='release', grace_time=.03,
            pressed_fn=lambda t: .08 <= t < .16 or .52 <= t < .60,
            speed_fn=lambda t: .12 if .08 <= t < .16 or .52 <= t < .60 else .001)
        self.assertEqual(len(control.curve_clock['releases']), 2)
        identities = {(e['session_id'], e['sequence']) for _, e in control.curve_clock['releases']}
        self.assertEqual(len(identities), 2)
        self.assertEqual(sum(p['phase'] == 'contact' for p in phases), 2)

    def test_never_with_coasting_disabled_does_not_send_release(self):
        control, _, phases, _ = self.run_scenario(
            coast_command_mode='scurve', estimator_switch_at='never', coasting_enabled=False,
            pressed_fn=lambda t: .08 <= t < .16)
        self.assertEqual(control.curve_clock['releases'], [])
        control.cf.param.set_value.assert_not_called()
        self.assertTrue(any(p['previous'] == 'contact' and p['command_mode'] == 'position_hold'
                            for p in phases))

    def test_non_speed_release_refusal_still_propagates(self):
        from Interaction.post_release_firmware_control_event import FirmwareReleaseRejectedError
        with self.assertRaises(FirmwareReleaseRejectedError):
            self.run_scenario(coast_command_mode='scurve', release_rejection=(7, 6),
                              pressed_fn=lambda t: .08 <= t < .16)

    def test_impulse_endpoint_handoff_sends_only_forward_rpi_correction(self):
        request = {'stop_heading_rad': 0., 'stop_distance_m': .4, 'stop_limit_m': .8}
        for along, valid_identity in ((.27, True), (.31, True), (.27, False)):
            with self.subTest(along=along, valid_identity=valid_identity), patch(
                    'Interaction.impulse_stop.configuration', return_value={'endpoint_tracking': True}), patch(
                    'Interaction.impulse_stop.ImpulseStop.request', return_value=request):
                control, commands, _, _ = self.run_scenario('model',
                    coast_command_mode='scurve', handoff_options={}, duration=1.2,
                    pressed_fn=lambda t: .08 <= t < .16, speed_fn=lambda t: 0.,
                    position_fn=lambda t: [.25, .1, 1.],
                    impulse_edge=(along, valid_identity))
                events = control._log_event.call_args_list
                completed = next(c.args[1] for c in events if c.args[0] == 'Level Coast S-Curve Completed')
                self.assertEqual(completed['completion_condition'], 'impulse_endpoint_handoff')
                corrections = [c.args[1] for c in events if c.args[0] == 'Impulse Position Correction Started']
                hold_time = control.curve_clock['start'] + .12
                after_hold = [args for t, name, args in commands
                              if t >= hold_time and name == 'send_position_setpoint']
                if valid_identity and along < .30:
                    self.assertEqual(len(corrections), 1)
                    self.assertAlmostEqual(corrections[0]['remaining_distance_m'], .03)
                    np.testing.assert_allclose(corrections[0]['goal_m'], [.28, .1, 1.])
                    self.assertTrue(any(args[0] > .25 for args in after_hold))
                else:
                    self.assertEqual(corrections, [])
                    self.assertEqual(after_hold, [])
                    self.assertTrue(any(c.args[0] == 'Level Coast Position Capture Completed'
                        and c.args[1]['capture_owner'] == 'firmware' for c in events))
                    self.assertEqual(any(c.args[0] == 'Impulse Position Correction Skipped'
                        for c in events), not valid_identity)

    def test_mass_emulation_dispatches_both_contact_modes_and_hands_off_impulse(self):
        for mass in (.089, .356):
            with self.subTest(mass=mass):
                control, _, phases, _ = self.run_scenario(
                    'model', duration=.45, coast_command_mode='scurve', handoff_options={},
                    estimator_switch_at='never', scurve_completion_s=1., push_mass_kg=mass,
                    push_assist_limit=2.,
                    pressed_fn=lambda t: .08 <= t < .20,
                    speed_fn=lambda t: .08 if .08 <= t < .24 else 0.)
                contact = next(p for p in phases if p['phase'] == 'contact')
                handoff = next(c.args[1] for c in control._log_event.call_args_list
                               if c.args[0] == 'Firmware Post-Release Brake Handoff')
                self.assertGreater(handoff['impulse_ns'], 0.)
                self.assertGreater(handoff['stop_distance_m'], 0.)
                integrated_speed = handoff['impulse_ns'] / mass
                if mass < .17:
                    self.assertEqual(contact['command_mode'], 'position_follow')
                    reference = [row for row in control.log_manager.groups['wrench_observer']
                                 if 'position_inertial_reference_xy_m' in row]
                    self.assertGreater(reference[-1]['position_inertial_reference_xy_m'][0],
                                       reference[0]['position_inertial_reference_xy_m'][0])
                    self.assertTrue(any(row['position_push_assist_acceleration_xy_m_s2'][0] > 0.
                                        for row in reference))
                    self.assertAlmostEqual(handoff['virtual_release_speed_m_s'], .08 + integrated_speed)
                    control.cf.send_packet.assert_not_called()
                else:
                    self.assertEqual(contact['command_mode'], 'firmware_push_render')
                    self.assertFalse(any('position_push_assist_acceleration_xy_m_s2' in row
                                         for row in control.log_manager.groups['wrench_observer']))
                    self.assertAlmostEqual(handoff['virtual_release_speed_m_s'], integrated_speed)
                    control.cf.send_packet.assert_called()

    def test_direct_pwm_replay_sends_extended_contact_commands_and_hands_off(self):
        import struct

        control, _, phases, _ = self.run_scenario(
            'model', duration=.45, coast_command_mode='scurve', handoff_options={},
            estimator_switch_at='never', scurve_completion_s=1., push_mass_kg=.356,
            pwm_replay_options={'profile': 'slide10_push1', 'torque_to_pwm_ratio': 8.},
            pressed_fn=lambda t: .08 <= t < .20,
            speed_fn=lambda t: .08 if .08 <= t < .24 else 0.,
            force_direction_fn=lambda t: [0., 1., 0.])
        contact = next(phase for phase in phases if phase['phase'] == 'contact')
        self.assertEqual(contact['command_mode'], 'firmware_direct_pwm')
        packets = [struct.unpack('<BffffHH', call.args[0].data)
                   for call in control.cf.send_packet.call_args_list]
        self.assertGreater(len(packets), 2)
        self.assertTrue(all(packet[:3] == (12, 0., 1.) for packet in packets))
        self.assertTrue(any(packet[4] > 0. for packet in packets))
        self.assertEqual([packet[5] for packet in packets], [1] * len(packets))
        self.assertEqual([packet[6] for packet in packets], list(range(1, len(packets) + 1)))
        self.assertEqual(len(control.curve_clock['releases']), 1)
        self.assertEqual(control.cf._direct_pwm_replay.status, 'idle')

    def run_scenario(self, detector='potentiometer', *, duration=.85, fault=None,
                     grace_start='speed_threshold', grace_time=.10,
                     pressed_fn=None, speed_fn=None, follow_yaw=False,
                     yaw_fn=None, state_delay=0., target_yaw=0., yaw_rate_damping=False,
                     ori_delay=0., yaw_confirm_delay=0., yaw_rate_fn=None,
                     sensor_present=True, sensor_fresh=True, command_mode='orientation',
                     position_options=None, coast_command_mode=None, duplicate_times=(),
                     velocity_fn=None, force_direction_fn=None, record_potentiometer=False,
                     vicon_velocity_fn=None, position_fn=None, scurve_completion_s=.12, estimator_delay_s=0.,
                     curve_fault=None, estimator_switch_at=None, force_config=None,
                     coasting_enabled=None, handoff_options=None, release_rejection=None,
                     release_rejection_delay_s=0., smooth_hover_transition=None,
                     initial_motion_options=None, vicon_unavailable_fn=None, impulse_edge=None,
                     push_mass_kg=None, push_assist_limit=None, pwm_replay_options=None, mixer_abort=False,
                     yield_results=None, warmup_timeouts=0):
        config = configuration(detector)
        config['record_potentiometer'] = record_potentiometer
        config['duration'] = duration
        config['grace_time'] = grace_time
        config['level_coast']['grace_start'] = grace_start
        config['level_coast']['follow_yaw'] = follow_yaw
        config['level_coast']['yaw_rate_damping'] = yaw_rate_damping
        config['level_coast']['command_mode'] = command_mode
        if command_mode == 'admittance':
            config['level_coast']['admittance'] = {'target_mass_g': 356, 'yield_threshold_n': .356}
        if initial_motion_options is not None:
            config['level_coast']['initial_motion']=initial_motion_options
        # These existing scenarios audit the explicit legacy comparison path.
        # New capture tests below opt into the new default separately.
        config['level_coast']['position_handoff'] = ({'enabled': False}
            if handoff_options is None else handoff_options)
        if estimator_switch_at is not None:
            config['level_coast']['estimator_switch_at'] = estimator_switch_at
        if coasting_enabled is not None:
            config['level_coast']['coasting_enabled'] = coasting_enabled
        if smooth_hover_transition is not None:
            config['level_coast']['smooth_hover_transition'] = smooth_hover_transition
        if coast_command_mode is not None:
            config['level_coast']['coast_command_mode'] = coast_command_mode
        if position_options is not None:
            config['level_coast']['position_control'] = position_options
        if push_assist_limit is not None:
            config['level_coast']['max_push_acceleration_m_s2'] = push_assist_limit
        bounds = dict(x_min=-1, x_max=1, y_min=-1, y_max=1, z_min=.3, z_max=2)
        if coast_command_mode == 'scurve':
            config['wrench_interaction_profile'] = 'level_coast'
            config['wrench_interaction'].pop('firmware_auto_brake')
            if push_mass_kg is not None:
                config['level_coast']['push_mass_emulation'] = True
                config['wrench_interaction'].update(force_estimator='specific_force', firmware_auto_brake={
                    'impulse_stop': {'mass_kg': push_mass_kg, 'friction_mu': .03,
                                     'max_distance_m': .65, 'boundary_margin_m': .2}})
            config = resolve_mission_profiles({'Interaction': {'config': config},
                                               'boundary_limits': bounds})['Interaction']['config']
        if force_config is not None:
            config['wrench_interaction'].update(force_config)
        if pwm_replay_options is not None:
            config['level_coast']['direct_pwm_replay'] = pwm_replay_options
        if impulse_edge is not None:
            config['wrench_interaction']['firmware_auto_brake']['impulse_stop'] = {'endpoint_tracking': True}
        original = copy.deepcopy(config)
        # Give the initial hover dwell its own time before scripted contacts.
        clock = {'t': -.30 if command_mode == 'admittance' else 0.}
        control = InteractionsControl.__new__(InteractionsControl)
        control.drone_id = 'lb11'
        control.ctrl_rate = 100
        control.mission = {'Interaction': {'config': config},
                           'drones': {'lb11': {'target': [0, 0, 1, target_yaw]}}}
        control.bounds = bounds
        control.lo_commander = FakeCommander()
        control.hl_commander = FakeCommander()
        control.cf = SimpleNamespace(param=SimpleNamespace(set_value=Mock(), set_value_raw=Mock()))
        if command_mode == 'admittance':
            from Interaction.translation_admittance import TranslationAdmittance
            stages = control.admittance_stages = []
            admittance = TranslationAdmittance(control.cf, None, config['level_coast']['admittance'])

            def admittance_event(event, push):
                stages.append((clock['t'], event))
                if event == 'release' and curve_fault == 'admittance_release':
                    raise RuntimeError('release not confirmed')
                admittance.push = push
            def standby():
                admittance.enabled = True
                admittance_event('standby', False)
            admittance.standby = standby
            control.admittance_codes = []
            def begin_admittance():
                control.admittance_codes.append(admittance.axis_code)
                admittance_event('begin', True)
            admittance.begin = begin_admittance
            def release_admittance():
                if not admittance.push:
                    return TranslationAdmittance.release(admittance)
                admittance_event('release', False)
                admittance.axis_code = 0
                return True if yield_results is None else yield_results.pop(0)
            admittance.release = release_admittance
            admittance.close = lambda: admittance_event('close', False)
            warm = []
            def sample():
                if mixer_abort and admittance.push and len(control.admittance_codes) == 1:
                    return {'fcKid.phase': 5, 'fcKid.reason': 5, 'fcKid.active': 0}
                ready = admittance.enabled and (not warm or clock['t']-warm[0] >= .30)
                if admittance.enabled and admittance.warmup_attempts <= warmup_timeouts:
                    if clock['t'] - stages[-1][0] >= .10:
                        return {'fcKid.phase': 5, 'fcKid.reason': 7, 'fcKid.active': 0}
                    ready = False
                return {'fcKid.phase': 2 if admittance.push else int(ready),
                        'fcKid.active': int(admittance.push), 'fcKid.reason': 0,
                        'fcKid.yieldN': .356 if admittance.enabled else 0.}
            admittance.sample = sample
            def abort(row, log_event, phase):
                with patch('Interaction.translation_admittance.confirm_firmware_mode_parameters'):
                    TranslationAdmittance.handle_abort(admittance, row, log_event, phase)
            admittance.handle_abort = abort
            if mixer_abort:
                def mix(group, now):
                    return {'time': now, 'fcKid.massG': 356 if warm else 0,
                            'fcKid.mixFault': 0 if warm else 3, 'fcKid.mixMotor': 1,
                            'fcKid.faultUs': 0 if warm else 12345}, 0.
                def recover(row, state, phase, log_event):
                    with patch('Interaction.translation_admittance.confirm_firmware_mode_parameters'):
                        TranslationAdmittance.recover(admittance, row, state, phase, log_event)
                    if admittance.enabled and not warm:
                        warm.append(clock['t'])
                admittance.logs = SimpleNamespace(get_nearest_group_log_data=mix)
                admittance.recover = recover
            control.cf._translation_admittance = admittance
        mass_telemetry = nullcontext()
        if push_mass_kg is not None:
            from Interaction.push_force_rendering import configuration as push_force_configuration
            control.mission['boundary_limits'] = bounds
            control.cf.send_packet = Mock()
            control.cf._push_force_rendering = push_force_configuration(config['level_coast'])
            if pwm_replay_options is not None:
                from Interaction.direct_pwm_replay import DirectPwmReplay, configuration as pwm_config
                control.cf._direct_pwm_replay = DirectPwmReplay(pwm_config(config, control.cf._push_force_rendering))
            mass_telemetry = patch('Interaction.level_coast.SpecificForceTelemetry', return_value=SimpleNamespace(
                diagnostics={'imu_age_s': 0.} if pwm_replay_options is not None else {}, config={'max_sample_age_s': .1},
                read=lambda _logs, state, _now: dict(
                    imu_timestamp=state['time'], specific_force_body_m_s2=[0., 0., 9.81],
                    gyro_body_rad_s=[0., 0., 0.])))
        control.cf._offboard_yaw_damping_active = False
        curve_clock = {'start': None, 'estimator': 2, 'requested': 2, 'due': 0.,
                       'releases': [], 'requests': [], 'closed': 0}
        if coast_command_mode == 'scurve':
            def request_estimator(contact, now=None):
                value = 3 if contact else 2
                if value != curve_clock['requested']:
                    curve_clock.update(requested=value, due=clock['t'] + estimator_delay_s)
                    curve_clock['requests'].append((clock['t'], value))
                    control.cf.param.set_value('stabilizer.estimator', str(value))
            def estimator_ready(now=None):
                if clock['t'] >= curve_clock['due']:
                    curve_clock['estimator'] = curve_clock['requested']
                return curve_clock['estimator'] == curve_clock['requested']
            def close_selector():
                curve_clock['closed'] += 1
                if estimator_switch_at != 'never':
                    control.cf.param.set_value('stabilizer.estimator', '2')
            control.cf._level_coast_estimator_selector = SimpleNamespace(
                prepared=True, request=request_estimator, ready=estimator_ready, close=close_selector)
            control.curve_clock = curve_clock
            control._firmware_brake_status_snapshot = lambda: ({
                'hlCommander.pRelAutoSt': (0 if curve_clock['start'] is None else
                    6 if curve_fault == 'abort' else
                    4 if clock['t'] >= curve_clock['start'] + scurve_completion_s else 2),
                'hlCommander.pRelReady': 1, 'hlCommander.pRelAutoTime': 0,
            }, 1000. + clock['t'])
            def curve_release(_cf, **event):
                if command_mode == 'admittance':
                    self.assertFalse(control.cf._translation_admittance.push,
                                     'S-curve started before admittance released roll')
                expected_estimator = 2 if estimator_switch_at == 'never' else 3
                self.assertEqual(curve_clock['estimator'], expected_estimator,
                                 'S-curve started before estimator confirmation')
                curve_clock['releases'].append((clock['t'], event))
                if release_rejection is not None:
                    from Interaction.post_release_firmware_control_event import FirmwareReleaseRejectedError
                    clock['t'] = round(clock['t'] + release_rejection_delay_s, 6)
                    raise FirmwareReleaseRejectedError(34)
                curve_clock['start'] = clock['t']
                if curve_fault == 'release':
                    raise RuntimeError('test release ACK failure')
                return event
            if release_rejection is not None:
                reason, detail = release_rejection
                control._capture_firmware_release_rejection = lambda receipt, **kwargs: (
                    {'hlCommander.pRelRejR': reason, 'hlCommander.pRelRejD': detail},
                    {'fresh_post_release_packet': True})
            class Notice:
                def __init__(self, _cf, **identity):
                    self.identity = identity
                def __enter__(self):
                    return self
                def __exit__(self, *_):
                    pass
                def acknowledge(self):
                    pass
                def wait(self, _):
                    if clock['t'] >= curve_clock['start'] + scurve_completion_s:
                        return dict(**self.identity, hold_position_m=[.25, .1, 1.], hold_yaw_rad=0.,
                                    firmware_hold_us_mod32=1234)
        if 'position' in (command_mode, coast_command_mode) or handoff_options is not None:
            from Interaction.tests.test_position_follow import parameters
            control.cf._offboard_position_pid = SimpleNamespace(prepared=fault != 'pid', parameters=parameters())
        yaw_requests = []
        yaw_samples = []
        def request_yaw(rate):
            yaw_requests.append(clock['t'])
            if fault == 'yaw':
                raise RuntimeError('yaw activation failed')
            ready = clock['t'] - yaw_requests[0] >= yaw_confirm_delay
            control.cf._offboard_yaw_damping_active = ready
            return ready
        def update_yaw(rate):
            yaw_samples.append((clock['t'], rate))
            if fault == 'yaw_switch' and clock['t'] >= .2:
                raise RuntimeError('yaw switching failed')
            active = abs(np.degrees(rate)) >= 10.
            return dict(yaw_rate_measured_deg_s=np.degrees(rate),
                        yaw_rate_damping_requested=active,
                        yaw_rate_damping_output_enabled=active,
                        yaw_rate_damping_switch_pending=False)
        control.cf._offboard_yaw_damping_guard = SimpleNamespace(
            prepared=True, request_enable=Mock(side_effect=request_yaw),
            update=Mock(side_effect=update_yaw), finish=Mock())
        control.yaw_requests = yaw_requests
        control.yaw_samples = yaw_samples
        control.pid_attitude_source = 'post-release-15state'
        control._pid_15state_control_active = False
        control.force_sensor = object() if sensor_present else None
        control._unsubscribe_contact_attitude_shadow = Mock()
        control.log_manager = FakeOnboardLogManager(1000.)
        if handoff_options is not None:
            original_nearest = control.log_manager.get_nearest_group_log_data
            original_latest = control.log_manager.get_latest_group_log_time
            def nearest(group, stamp):
                if group == 'POSITION_HANDOFF':
                    return {'controller.roll': 0., 'controller.pitch': 0., 'time': 1000.+clock['t']}, 0.
                if group == 'IMPULSE_EDGE' and impulse_edge is not None:
                    along, valid_identity = impulse_edge
                    _, event = curve_clock['releases'][-1]
                    return {'prTerm.session': event['session_id'],
                            'prTerm.seq': event['sequence'] - int(not valid_identity),
                            'prTerm.impTarget': .30, 'prTerm.impAlong': along,
                            'prTerm.impStatus': 1, 'prTerm.impValid': 1}, 0.
                return original_nearest(group, stamp)
            control.log_manager.get_nearest_group_log_data = nearest
            control.log_manager.get_latest_group_log_time = lambda group: (
                1000.+clock['t'] if group == 'POSITION_HANDOFF' else original_latest(group))
        control._log_event = Mock()
        control._handoff_translation_hold = Mock()
        commands = []
        control.command_estimators = []
        control.command_authorities = []
        for name in ('send_position_setpoint', 'send_zdistance_setpoint'):
            original_sender = getattr(control.lo_commander, name)
            def send(*args, name=name, original_sender=original_sender):
                commands.append((clock['t'], name, args))
                control.command_estimators.append(curve_clock['estimator'])
                control.command_authorities.append(control._pid_15state_control_active)
                original_sender(*args)
            setattr(control.lo_commander, name, send)

        def sleep(seconds):
            if fault == 'battery' and clock['t'] >= .2:
                raise LowBatteryException('test battery abort')
            clock['t'] = round(clock['t'] + seconds, 6)
            self.assertLess(clock['t'], 2., 'duration did not terminate the loop')

        def pressed():
            t = clock['t']
            if pressed_fn is not None:
                return pressed_fn(t)
            return .08 <= t < .16 or .21 <= t < .26 or .36 <= t < .38 or .52 <= t < .60

        def state():
            t = clock['t']
            if fault == 'capture_age' and t >= .6:
                t = .6
            if t in duplicate_times:
                t = round(t - .01, 6)
            if state_delay and t < state_delay:
                return None
            speed = .12 if .08 <= t < .3 or .52 <= t < .66 else .02 if t >= .3 else 0.
            if speed_fn is not None:
                speed = speed_fn(t)
            position = np.asarray(position_fn(t) if position_fn else [t/10, 0., 1.], dtype=float)
            if fault == 'boundary' and t >= .2:
                position[0] = 2.
            return dict(time=1000.+t-(.2 if fault == 'state' and t >= .2 else 0),
                position=position,
                velocity=np.asarray(velocity_fn(t) if velocity_fn else [speed, 0., 0.], dtype=float),
                attitude_rpy=np.array([0., 0., np.radians(yaw_fn(t) if yaw_fn else 0.)]),
                angular_velocity=np.array([0., 0., np.radians(yaw_rate_fn(t) if yaw_rate_fn else 0.)]),
                position_skew_s=0., angular_rate_skew_s=0., yaw_control_skew_s=None,
                yaw_control_command=None, motor_skew_s=0., motor_state={
                    'time':1000.+t-(.2 if fault == 'motor' and t >= .2 else 0),
                    'motor.m1':30000, 'motor.m2':30000, 'motor.m3':30000, 'motor.m4':30000, 'pm.vbat':8.})

        def force_world():
            direction = force_direction_fn(clock['t']) if force_direction_fn else [1., 0., 0.]
            return np.asarray(direction, dtype=float) * (.3 if pressed() else 0.)

        def sensor(*_):
            t = clock['t']
            return dict(force_sensor_fresh=sensor_fresh and not (fault == 'sensor' and t >= .2),
                        force_sensor_sample_monotonic_time=t, force_sensor_sample_time=1000.+t,
                        force_sensor_compression_force_N=.3 if pressed() else 0.,
                        force_sensor_external_force_N=force_world().tolist())

        control._get_synchronized_onboard_wrench_state = state
        def vicon_velocity(reference_state, *, max_time_skew_s):
            self.assertIsNone(max_time_skew_s)
            if fault == 'vicon' and clock['t'] >= .2:
                raise StaleLocalizationError('test stale Vicon velocity')
            velocity = (vicon_velocity_fn(clock['t']) if vicon_velocity_fn
                        else reference_state['velocity'])
            return np.asarray(velocity, dtype=float), reference_state['time'], 0.
        control._vicon_velocity_reference_for_onboard_state = vicon_velocity
        def vicon_motion(reference_state, *, max_time_skew_s):
            self.assertEqual(max_time_skew_s, .035)
            if vicon_unavailable_fn is not None and vicon_unavailable_fn(clock['t']):
                raise ViconMotionUnavailable('test delayed Vicon frame')
            velocity, stamp, skew = vicon_velocity(reference_state, max_time_skew_s=None)
            return reference_state['position'].copy(), velocity, stamp, skew
        control._vicon_motion_reference_for_onboard_state = vicon_motion
        control._safe_sleep = sleep
        control._force_sensor_log_fields = sensor
        real_update = OnboardMomentumWrenchPipeline.update

        def model_update(pipeline, **kwargs):
            # Use the real model contact detector with controlled wrench input;
            # model fitting itself is covered by the pipeline's existing tests.
            detector_state = pipeline.detector
            pipeline.detector = copy.deepcopy(detector_state)
            pipeline.detector.translation.enabled = False
            result = real_update(pipeline, **kwargs)
            pipeline.detector = detector_state
            estimate = replace(result.estimate, external_force=force_world(), force_covariance=np.eye(3)*.0001,
                measurement_rejected=False)
            return replace(result, estimate=estimate, contacts=pipeline.detector.update(estimate))

        expected = {'battery':LowBatteryException, 'state':StaleLocalizationError,
                    'boundary':BoundaryExceededError, 'motor':RuntimeError, 'sensor':RuntimeError,
                    'yaw':RuntimeError, 'yaw_switch':RuntimeError, 'target':BoundaryExceededError,
                    'pid':RuntimeError, 'vicon':StaleLocalizationError,
                    'capture_age':StaleLocalizationError, 'vicon_timeout': ViconMotionUnavailable}
        if fault == 'target':
            control.bounds['x_max'] = .05
        with mass_telemetry, patch('Interaction.level_coast.time.time', side_effect=lambda:1000.+clock['t']), \
                patch('Interaction.level_coast.DETECTION_TO_ORI_DELAY_S', ori_delay), \
                patch('Interaction.level_coast.time.monotonic', side_effect=lambda:clock['t']), \
                patch('Interaction.level_coast.apply_detection_calibration', side_effect=lambda c,*_:c), \
                patch('Interaction.level_coast_scurve.FirmwareHoldNotification',
                      Notice if coast_command_mode == 'scurve' else Mock()), \
                patch('Interaction.level_coast_scurve.handoff_pi_release_to_firmware',
                      side_effect=curve_release if coast_command_mode == 'scurve' else None), \
                patch.object(OnboardMomentumWrenchPipeline, 'update',
                             model_update if detector == 'model' else real_update):
            if fault or curve_fault:
                with self.assertRaises(expected[fault] if fault else RuntimeError):
                    control._run_translation()
            else:
                control._run_translation()
        self.assertEqual(config, original)
        control._handoff_translation_hold.assert_not_called()
        self.assertEqual(control.hl_commander.calls, [])
        phases = [c.args[1] for c in control._log_event.call_args_list
                  if c.args[0] == 'Level Coast Phase Changed']
        return control, commands, phases, clock['t']

    def test_non_model_detection_ignores_specific_force_without_raw_imu(self):
        for detector in ('potentiometer', 'vel'):
            for coast in ('orientation', 'scurve'):
                with self.subTest(detector=detector, coast=coast):
                    control, _, phases, _ = self.run_scenario(
                        detector, coast_command_mode=coast,
                        force_config={'force_estimator': 'specific_force',
                                      'specific_force': {'window_s': -1}})
                    self.assertIn('contact', [p['phase'] for p in phases])
                    self.assertTrue(any(p['released'] for p in phases))
                    rows=control.log_manager.groups['wrench_observer']
                    self.assertTrue(rows)
                    self.assertTrue(all(r['force_estimator']=='momentum' for r in rows))
                    self.assertTrue(all('imu_cf_timestamp_ms' not in r for r in rows))

    def test_handoff_uses_vicon_velocity_while_detector_retains_onboard_velocity(self):
        for detector in ('potentiometer', 'model', 'vel'):
            for coast in ('orientation', 'position'):
                with self.subTest(detector=detector, coast=coast):
                    _, _, phases, _ = self.run_scenario(
                        detector, coast_command_mode=coast,
                        pressed_fn=lambda t: .08 <= t < .16,
                        speed_fn=lambda t: .12 if .08 <= t < .25 else .02,
                        vicon_velocity_fn=lambda t: [.2 if t < .4 else .02, 0., 0.])
                    capture = next(p for p in phases if p['previous'] == 'coast')
                    self.assertAlmostEqual(capture['elapsed_s'], .4)
                    self.assertEqual(capture['stop_velocity_source'], 'vicon_position_kf')
                    self.assertAlmostEqual(capture['onboard_stop_speed_value_m_s'], .02)
                    self.assertAlmostEqual(capture['stop_speed_value_m_s'], .02)

    def test_stale_vicon_does_not_fall_back_to_onboard_handoff(self):
        self.run_scenario('potentiometer', fault='vicon')

    def test_position_packets_use_vicon_motion_and_onboard_pid_compensation(self):
        for detector in ('potentiometer', 'model'):
            for contact_mode in ('position', 'orientation'):
                with self.subTest(detector=detector, contact=contact_mode):
                    control, _, _, _ = self.run_scenario(
                        detector, command_mode=contact_mode, coast_command_mode='position',
                        pressed_fn=lambda t: .08 <= t < .16,
                        speed_fn=lambda t: .12 if .08 <= t < .7 else .02,
                        vicon_velocity_fn=lambda t: [.2 if t < .7 else .01, 0., 0.])
                    rows = control.log_manager.groups['wrench_observer']
                    following = [r for r in rows if r['command_mode'] == 'position_follow']
                    self.assertTrue(following)
                    for row in following:
                        self.assertEqual(row['position_motion_velocity_source'], 'vicon_position_kf')
                        self.assertEqual(row['position_pid_velocity_source'], 'crazyflie_state_estimate')
                        np.testing.assert_allclose(row['position_motion_velocity_m_s'], [.2, 0., 0.])
                        np.testing.assert_allclose(row['position_onboard_velocity_m_s'], [.12, 0., 0.])
                        # Reproduce the actual FC cascade from the transmitted
                        # position target, rather than trusting derived metadata.
                        fc_error = 1.9 * (row['position_command_m'][0] - row['position_m'][0]) - .12
                        if row['phase'] == 'contact':
                            self.assertAlmostEqual(fc_error, 0.)
                        elif row['position_velocity_retention_requested'] < 1.:
                            self.assertLess(fc_error, 0.)
                    capture = next(r for r in rows if r.get('position_capture_projected'))
                    projection = .01 / (9.81 * np.radians(30.))
                    self.assertAlmostEqual(capture['position_capture_stop_projection_m'][0], projection)
                    self.assertAlmostEqual(capture['position_offset_m'][0], projection + (.02 - .01) / 1.9)

    def test_position_modes_abort_on_stale_vicon_without_velocity_fallback(self):
        for contact, coast in (('position', 'position'), ('position', 'orientation'),
                               ('orientation', 'position')):
            with self.subTest(contact=contact, coast=coast):
                self.run_scenario('potentiometer', command_mode=contact,
                                  coast_command_mode=coast, fault='vicon')

    def test_vicon_low_speed_can_capture_while_onboard_velocity_is_still_high(self):
        for detector in ('potentiometer', 'model'):
            with self.subTest(detector=detector):
                _, _, phases, _ = self.run_scenario(
                    detector, pressed_fn=lambda t: .08 <= t < .16,
                    speed_fn=lambda t: .12 if t >= .08 else 0.,
                    vicon_velocity_fn=lambda t: [.12 if t < .3 else .02, 0., 0.])
                capture = next(p for p in phases if p['previous'] == 'coast')
                self.assertAlmostEqual(capture['elapsed_s'], .3)
                self.assertAlmostEqual(capture['onboard_stop_speed_value_m_s'], .12)
                self.assertAlmostEqual(capture['stop_speed_value_m_s'], .02)

    def test_pot_and_model_orientation_capture_ignores_lateral_drift_but_position_does_not(self):
        def velocity(t):
            if t < .08:
                return [0, 0, 0]
            if t < .16:
                return [.12, .2, 0]
            if t < .30:
                return [.06, .2, 0]
            return [.02, .2, 0] if t < .6 else [.01, .01, 0]

        for detector in ('potentiometer', 'model'):
            for contact in ('orientation', 'position'):
                for coast in ('orientation', 'position'):
                    with self.subTest(detector=detector, contact=contact, coast=coast):
                        control, commands, phases, _ = self.run_scenario(
                            detector, command_mode=contact, coast_command_mode=coast,
                            pressed_fn=lambda t: .08 <= t < .16, velocity_fn=velocity,
                            force_direction_fn=lambda t: [1, 0, 0] if t < .12 else [0, 1, 0])
                        capture = next(p for p in phases if p['previous'] == 'coast' and p['phase'] == 'grace')
                        self.assertAlmostEqual(capture['elapsed_s'], .3 if coast == 'orientation' else .6)
                        self.assertEqual(capture['interaction_direction_xy'], [1., 0.])
                        expected_source = 'potentiometer_force_world' if detector == 'potentiometer' else 'model_force'
                        self.assertEqual(capture['interaction_direction_source'], expected_source)
                        if coast == 'orientation':
                            self.assertGreater(capture['xy_speed_m_s'], .2)
                            self.assertAlmostEqual(capture['stop_speed_value_m_s'], .02)
                            self.assertTrue(any(t == .3 and n == 'send_position_setpoint' for t, n, _ in commands))
                        else:
                            self.assertEqual(capture['stop_speed_metric'], 'xy_norm')

    def test_velocity_detector_locks_onset_axis_for_orientation_coast(self):
        def velocity(t):
            if t < .08:
                return [0, 0, 0]
            if t < .16:
                return [0, -.15, 0]
            return [.06, -.05, 0] if t < .3 else [.06, -.02, 0]

        _, commands, phases, _ = self.run_scenario('vel', velocity_fn=velocity)
        capture = next(p for p in phases if p['previous'] == 'coast' and p['phase'] == 'grace')
        self.assertAlmostEqual(capture['elapsed_s'], .3)
        self.assertEqual(capture['interaction_direction_xy'], [0., -1.])
        self.assertEqual(capture['interaction_direction_source'], 'onset_velocity')
        self.assertAlmostEqual(capture['stop_speed_value_m_s'], .02)
        self.assertTrue(any(t == .3 and n == 'send_position_setpoint' for t, n, _ in commands))

    def test_all_phase_mode_pairs_send_selected_packets_and_preempt_for_every_detector(self):
        def pressed(t):
            return .08 <= t < .16 or .34 <= t < .42

        def speed(t):
            return .12 if pressed(t) else .06 if .16 <= t < .6 else .02

        for detector in ('model', 'potentiometer', 'vel'):
            for contact_mode in ('orientation', 'position'):
                for coast_mode in ('orientation', 'position'):
                    with self.subTest(detector=detector, contact=contact_mode, coast=coast_mode):
                        control, commands, phases, _ = self.run_scenario(
                            detector, command_mode=contact_mode, coast_command_mode=coast_mode,
                            grace_start='release', pressed_fn=pressed, speed_fn=speed)
                        self.assertEqual([p['phase'] for p in phases],
                                         ['ready', 'contact', 'coast', 'contact', 'coast', 'ready'])
                        self.assertEqual(sum(p['coast_preempted'] for p in phases), 1)
                        sent = {round(t, 6): (name, args) for t, name, args in commands}
                        for row in control.log_manager.groups['wrench_observer']:
                            phase = row['phase']
                            selected = coast_mode if phase == 'coast' else contact_mode
                            name, args = sent[round(row['time'] - 1000., 6)]
                            if phase in ('contact', 'coast') and selected == 'orientation':
                                self.assertEqual(row['command_mode'], 'level_zdistance')
                                self.assertEqual((name, args), ('send_zdistance_setpoint', (0., 0., 0., 1.)))
                                self.assertNotIn('position_velocity_retention_requested', row)
                            else:
                                self.assertEqual(name, 'send_position_setpoint')
                                self.assertEqual(args[2:], (1., 0.))
                                if phase in ('contact', 'coast'):
                                    self.assertEqual(row['command_mode'], 'position_follow')
                                    np.testing.assert_allclose(args[:3], row['position_command_m'])
                        for (_, name, _), authority in zip(commands, control.command_authorities):
                            self.assertEqual(authority, name == 'send_zdistance_setpoint')
                        transitions = [c.args[1] for c in control._log_event.call_args_list
                                       if c.args[0] == 'Level Coast Command Mode Changed']
                        if contact_mode != coast_mode:
                            self.assertEqual(sum(r['phase'] == 'coast' for r in transitions), 2)
                            self.assertEqual(sum(r['phase'] == 'contact' for r in transitions), 2)
                        if coast_mode == 'position':
                            for phase in (p for p in phases if p['phase'] == 'coast'):
                                first = next(r for r in control.log_manager.groups['wrench_observer']
                                             if abs(r['time'] - 1000. - phase['elapsed_s']) < 1e-6)
                                self.assertEqual(first['position_velocity_retention_requested'], 1.)
                        if 'position' in (contact_mode, coast_mode):
                            control.cf.param.set_value_raw.assert_not_called()

    def test_mixed_modes_early_release_and_preemption_preserve_position_delay(self):
        for detector in ('potentiometer', 'model'):
            for contact, coast in (('position', 'orientation'), ('orientation', 'position')):
                with self.subTest(detector=detector, contact=contact):
                    control, commands, phases, _ = self.run_scenario(
                        detector, command_mode=contact, coast_command_mode=coast,
                        grace_start='release', ori_delay=.1,
                        pressed_fn=lambda t: .08 <= t < .16 or .40 <= t < .48,
                        speed_fn=lambda t: .12 if .08 <= t < .7 else .02)
                    self.assertTrue(any(p['coast_preempted'] for p in phases))
                    rows = control.log_manager.groups['wrench_observer']
                    self.assertTrue(any(r['phase'] == 'coast' and r['ori_delay_pending'] for r in rows))
                    sent = {round(t, 6): (name, args) for t, name, args in commands}
                    for row in rows:
                        if row['ori_delay_pending']:
                            self.assertEqual(row['command_mode'], 'position_hold')
                            self.assertEqual(sent[round(row['time']-1000., 6)][0], 'send_position_setpoint')
                    active = [r for r in rows if r['command_mode'] != 'position_hold']
                    self.assertTrue(active)
                    self.assertEqual({r['phase'] for r in active}, {'coast'})
                    self.assertEqual({r['command_mode'] for r in active},
                                     {'position_follow' if coast == 'position' else 'level_zdistance'})

    def test_low_speed_release_captures_using_coast_policy_even_without_coast_packet(self):
        for detector in ('potentiometer', 'model'):
            for contact, coast in (('position', 'orientation'), ('orientation', 'position')):
                with self.subTest(detector=detector, contact=contact):
                    control, _, phases, _ = self.run_scenario(
                        detector, command_mode=contact, coast_command_mode=coast,
                        pressed_fn=lambda t: .08 <= t < .16,
                        speed_fn=lambda t: .12 if .08 <= t < .16 else .01)
                    release = next(r for r in control.log_manager.groups['wrench_observer']
                                   if r['release_confirmed'])
                    self.assertEqual(release['phase'], 'grace')
                    capture = next(p for p in phases if p['released'])
                    if coast == 'position':
                        self.assertTrue(release['position_capture_projected'])
                        self.assertGreater(capture['hold_position_m'][0], release['position_m'][0])
                    else:
                        self.assertNotIn('position_capture_projected', release)
                        np.testing.assert_allclose(capture['hold_position_m'], release['position_m'])

    def test_duplicate_state_resends_selected_coast_packet_without_advancing(self):
        for contact, coast in (('position', 'orientation'), ('orientation', 'position')):
            with self.subTest(contact=contact):
                control, commands, _, _ = self.run_scenario(
                    command_mode=contact, coast_command_mode=coast, duplicate_times=(.24,))
                sent = {t: (name, args) for t, name, args in commands}
                self.assertEqual(sent[.24], sent[.23])
                self.assertEqual(sent[.24][0], 'send_position_setpoint' if coast == 'position'
                                 else 'send_zdistance_setpoint')
                self.assertFalse(any(abs(r['time'] - 1000.24) < 1e-6
                                     for r in control.log_manager.groups['wrench_observer']))

    def test_mixed_mode_faults_abort_and_clear_authority(self):
        for contact, coast in (('position', 'orientation'), ('orientation', 'position')):
            for fault in ('state', 'motor', 'sensor', 'battery', 'boundary', 'target', 'pid'):
                with self.subTest(contact=contact, fault=fault):
                    control, _, _, _ = self.run_scenario(
                        command_mode=contact, coast_command_mode=coast, fault=fault)
                    self.assertFalse(control._pid_15state_control_active)

    def test_mixed_modes_preserve_yaw_packet_semantics(self):
        for contact, coast in (('position', 'orientation'), ('orientation', 'position')):
            for follow in (False, True):
                with self.subTest(contact=contact, follow_yaw=follow):
                    control, commands, _, _ = self.run_scenario(
                        command_mode=contact, coast_command_mode=coast,
                        follow_yaw=follow, yaw_rate_damping=not follow,
                        yaw_fn=lambda t: 30*t)
                    for t, name, args in commands:
                        if name == 'send_zdistance_setpoint':
                            self.assertEqual(args, (0., 0., 0., 1.))
                        else:
                            self.assertAlmostEqual(args[3], 30*t if follow else 0.)
                    if not follow:
                        self.assertTrue(control.yaw_requests)
                        control.cf._offboard_yaw_damping_guard.finish.assert_called_once()

    def test_position_mode_only_sends_position_in_contact_and_coast_for_all_detectors(self):
        def speed(t):
            if .08 <= t < .16 or .52 <= t < .60:
                return .12
            if .16 <= t < .30 or .60 <= t < .66:
                return .05  # Below velocity release, above position-capture gate.
            return .02 if t >= .30 else 0.
        for detector in ('potentiometer','model','vel'):
            with self.subTest(detector=detector):
                control, commands, phases, _ = self.run_scenario(
                    detector, command_mode='position', speed_fn=speed)
                self.assertTrue(all(n=='send_position_setpoint' for _,n,_ in commands))
                rows=control.log_manager.groups['wrench_observer']
                moving=[r for r in rows if r['command_mode']=='position_follow']
                self.assertEqual({r['phase'] for r in moving},{'contact','coast'})
                for row in moving:
                    self.assertGreaterEqual(row['position_command_m'][0],row['position_m'][0])
                    self.assertEqual(row['position_command_m'][2],1.)
                self.assertFalse(control._pid_15state_control_active)
                control.cf.param.set_value_raw.assert_not_called()  # No in-flight PID reset/write.

    def test_position_capture_freezes_forward_target_without_changing_grace_semantics(self):
        control, commands, phases, _=self.run_scenario(command_mode='position',grace_start='release')
        capture=next(r for r in phases if r['previous']=='coast' and r['phase']=='grace')
        t=capture['elapsed_s']
        target=capture['hold_position_m']
        self.assertGreater(target[0],t/10)
        self.assertTrue(any(np.allclose(a[:3],target) for ct,_,a in commands if ct>=t))
        self.assertTrue(any(r['phase']=='ready' for r in phases))

    def test_position_delay_yaw_and_safety_use_existing_lifecycle(self):
        control,commands,phases,_=self.run_scenario(command_mode='position',ori_delay=.1,
                                                  follow_yaw=True,yaw_fn=lambda t:30*t)
        rows=control.log_manager.groups['wrench_observer']
        self.assertTrue(any(r['ori_delay_pending'] for r in rows))
        self.assertTrue(all(r['command_mode']=='position_hold' for r in rows if r['ori_delay_pending']))
        for t,_,a in commands:
            self.assertAlmostEqual(a[3],30*t)
        for fault in ('state','motor','sensor','battery','boundary','target'):
            self.run_scenario(command_mode='position',fault=fault)

    def test_delay_sends_only_pos_until_deadline_for_all_detectors(self):
        for detector in ('potentiometer', 'vel', 'model'):
            with self.subTest(detector=detector):
                control, commands, phases, _ = self.run_scenario(detector, ori_delay=.1)
                onsets = [p['elapsed_s'] for p in phases if p['phase'] == 'contact']
                self.assertEqual(len(onsets), 2)
                for onset in onsets:
                    delayed = [(t,n,a) for t,n,a in commands if onset <= t < onset+.1-1e-8]
                    self.assertTrue(delayed)
                    self.assertTrue(all(n == 'send_position_setpoint' for _,n,_ in delayed))
                    first_ori = next(t for t,n,_ in commands
                                     if t >= onset and n == 'send_zdistance_setpoint')
                    self.assertGreaterEqual(first_ori-onset, .1-1e-8)
                    self.assertLessEqual(first_ori-onset, .111)
                modes = [c.args[1] for c in control._log_event.call_args_list
                         if c.args[0] == 'Level Coast Command Mode Changed'
                         and c.args[1]['command_mode'] == 'level_zdistance']
                self.assertEqual(len(modes), 2)
                self.assertTrue(all(m['since_detection_s'] >= .1-1e-8 for m in modes))

    def test_delay_does_not_block_duration_abort_or_early_release(self):
        control, commands, phases, elapsed = self.run_scenario(duration=.23, ori_delay=.5)
        self.assertTrue(any(p['released'] for p in phases))
        self.assertTrue(all(n == 'send_position_setpoint' for _, n, _ in commands))
        self.assertAlmostEqual(elapsed, .23)
        for fault in ('battery', 'state', 'motor', 'sensor', 'boundary'):
            with self.subTest(fault=fault):
                control, _, _, _ = self.run_scenario(fault=fault, ori_delay=.5)
                self.assertFalse(control._pid_15state_control_active)

    def test_potentiometer_two_contacts_and_ignored_contact_during_coast_and_grace(self):
        control, commands, phases, elapsed = self.run_scenario()
        self.assertEqual([p['phase'] for p in phases].count('contact'), 2)
        first_grace = next(p for p in phases if p['phase'] == 'grace')
        self.assertGreaterEqual(first_grace['elapsed_s'], .3)
        self.assertEqual([p['phase'] for p in phases][:6],
                         ['ready', 'contact', 'coast', 'grace', 'prepare', 'ready'])
        for t, name, args in commands:
            if .1 <= t < .3 or .55 <= t < .66:
                self.assertEqual(name, 'send_zdistance_setpoint')
                self.assertEqual(args, (0., 0., 0., 1.))
            if .3 <= t < .4:
                self.assertEqual(name, 'send_position_setpoint')
                self.assertAlmostEqual(args[0], .03)
        self.assertAlmostEqual(elapsed, .85)
        self.assertEqual([c.args for c in control.cf.param.set_value.call_args_list],
                         [('kalmanPRel.controlRp','1'), ('kalmanPRel.controlRp','0')]*2)

    def test_model_and_velocity_selectors_reach_level_and_grace(self):
        for detector in ('model', 'vel'):
            with self.subTest(detector=detector):
                _, commands, phases, _ = self.run_scenario(detector)
                self.assertEqual([p['phase'] for p in phases].count('contact'), 2)
                self.assertIn('grace', [p['phase'] for p in phases])
                self.assertTrue(any(n == 'send_zdistance_setpoint' for _, n, _ in commands))
                self.assertTrue(all(a == (0.,0.,0.,1.) for _, n, a in commands
                                    if n == 'send_zdistance_setpoint'))

    def test_optional_sensing_is_logged_without_changing_model_or_velocity_decisions(self):
        for detector in ('model', 'vel'):
            baseline, commands, phases, _ = self.run_scenario(detector, sensor_present=False)
            self.assertTrue(all('force_sensor_fresh' not in row
                for row in baseline.log_manager.groups['wrench_observer']))
            for fresh in (True, False):
                with self.subTest(detector=detector, fresh=fresh):
                    control, sensed_commands, sensed_phases, _ = self.run_scenario(
                        detector, sensor_fresh=fresh, record_potentiometer=True)
                    self.assertEqual(commands, sensed_commands)
                    self.assertEqual(phases, sensed_phases)
                    rows = control.log_manager.groups['wrench_observer']
                    self.assertTrue(rows)
                    self.assertTrue(all(row['force_sensor_fresh'] == fresh for row in rows))
                    self.assertTrue(all('force_sensor_compression_force_N' in row for row in rows))

    def test_follow_yaw_updates_all_hold_phases_but_never_becomes_a_yaw_rate(self):
        def yaw(t):
            return 170. + 50*t if t < .2 else -180. + 50*(t-.2)

        for follow in (False, True):
            with self.subTest(follow=follow):
                _, commands, phases, _ = self.run_scenario(
                    follow_yaw=follow, yaw_fn=yaw, target_yaw=90.)
                hold_phases = set()
                for t, name, args in commands:
                    phase = next((p['phase'] for p in reversed(phases)
                                  if p['elapsed_s'] <= t), 'prepare')
                    if name == 'send_position_setpoint':
                        hold_phases.add(phase)
                        self.assertAlmostEqual(args[3], yaw(t) if follow else 0.)
                    else:
                        self.assertEqual(args, (0., 0., 0., 1.))
                self.assertEqual(hold_phases, {'prepare', 'ready', 'grace'})

    def test_follow_yaw_waits_for_first_fresh_state(self):
        _, commands, _, _ = self.run_scenario(
            follow_yaw=True, yaw_fn=lambda t: 45., state_delay=.02)
        self.assertGreaterEqual(commands[0][0], .02)
        self.assertEqual(commands[0][2][3], 45.)

    def test_yaw_damping_waits_for_stability_and_confirmation_before_detection(self):
        control, commands, phases, _ = self.run_scenario(
            yaw_rate_damping=True, yaw_confirm_delay=.06,
            speed_fn=lambda t: .12 if t < .1 else 0.)
        self.assertGreaterEqual(control.yaw_requests[0], .12)
        ready = next(p for p in phases if p['phase'] == 'ready')
        self.assertGreaterEqual(ready['elapsed_s'], control.yaw_requests[0] + .06)
        self.assertTrue(all(name == 'send_position_setpoint'
            for t, name, _ in commands if t < ready['elapsed_s']))
        self.assertEqual(sum(c.args[0] == 'Level Coast Yaw Damping Enabled'
            for c in control._log_event.call_args_list), 1)
        self.assertLessEqual(max(control.yaw_requests), ready['elapsed_s'])

    def test_yaw_damping_never_starts_if_not_stable_or_disabled(self):
        for enabled, speed in ((True, .12), (False, 0.)):
            control, _, _, _ = self.run_scenario(yaw_rate_damping=enabled,
                speed_fn=lambda t: speed)
            self.assertEqual(control.yaw_requests, [])
            self.assertEqual(control.yaw_samples, [])

    def test_yaw_deadband_receives_body_z_rate_in_every_phase_after_activation(self):
        rate = lambda t: -20. if .15 <= t < .35 else 5.
        control, commands, phases, _ = self.run_scenario(
            yaw_rate_damping=True, yaw_rate_fn=rate, yaw_confirm_delay=.01, ori_delay=.02)
        ready = next(p['elapsed_s'] for p in phases if p['phase'] == 'ready')
        self.assertTrue(control.yaw_samples)
        for t, rate_rad_s in control.yaw_samples:
            self.assertGreaterEqual(t, ready)
            self.assertAlmostEqual(np.degrees(rate_rad_s), rate(t))
        # Both position and level commands share the same rate gating, including
        # delay, coast, grace, and the repeated preparation phase.
        self.assertEqual([t for t, _ in control.yaw_samples],
                         [t for t, _, _ in commands if t >= ready])
        control.cf._offboard_yaw_damping_guard.finish.assert_called_once_with()

    def test_yaw_switch_failure_exits_to_landing_and_clears_attitude_authority(self):
        control, commands, _, _ = self.run_scenario(yaw_rate_damping=True, fault='yaw_switch')
        self.assertLess(commands[-1][0], .2)
        self.assertFalse(control._pid_15state_control_active)
        control.cf._offboard_yaw_damping_guard.finish.assert_called_once_with()

    def test_yaw_confirmation_failure_never_arms_detection(self):
        control, commands, phases, _ = self.run_scenario(yaw_rate_damping=True, fault='yaw')
        self.assertEqual(phases, [])
        self.assertTrue(all(name == 'send_position_setpoint' for _, name, _ in commands))

    def test_yaw_damping_keeps_standard_packets_and_ignores_changing_heading(self):
        _, commands, _, _ = self.run_scenario(yaw_rate_damping=True,
            yaw_fn=lambda t: 170. - 340*t, target_yaw=90.)
        for _, name, args in commands:
            if name == 'send_position_setpoint':
                self.assertEqual(args[3], 0.)
            else:
                self.assertEqual(name, 'send_zdistance_setpoint')
                self.assertEqual(args, (0., 0., 0., 1.))

    def test_release_grace_preempts_coast_for_all_detectors(self):
        def pressed(t):
            return .08 <= t < .16 or .34 <= t < .42

        def speed(t):
            return .12 if pressed(t) else .06 if .16 <= t < .6 else .02

        for detector in ('model', 'potentiometer', 'vel'):
            with self.subTest(detector=detector):
                control, commands, phases, _ = self.run_scenario(
                    detector, grace_start='release', pressed_fn=pressed, speed_fn=speed)
                self.assertEqual([p['phase'] for p in phases],
                                 ['ready', 'contact', 'coast', 'contact', 'coast', 'ready'])
                preemption = next(p for p in phases if p['coast_preempted'])
                self.assertGreaterEqual(preemption['elapsed_s'], .34)
                self.assertLess(preemption['elapsed_s'], .42)
                for t, name, args in commands:
                    if .10 <= t < .6:
                        self.assertEqual((name, args), ('send_zdistance_setpoint', (0.,0.,0.,1.)))
                    if t >= .6:
                        self.assertEqual(name, 'send_position_setpoint')
                        self.assertAlmostEqual(args[0], .06)
                self.assertFalse(control._pid_15state_control_active)

    def test_release_grace_discards_early_model_evidence_and_preserves_safety(self):
        _, _, phases, _ = self.run_scenario('model', grace_start='release',
            pressed_fn=lambda t: .08 <= t < .16 or .20 <= t < .23,
            speed_fn=lambda t: .12 if .08 <= t < .6 else .02)
        self.assertEqual(sum(p['phase'] == 'contact' for p in phases), 1)
        for fault in ('battery', 'state', 'motor', 'sensor', 'boundary'):
            with self.subTest(fault=fault):
                self.run_scenario(grace_start='release', fault=fault)

    def test_duration_expires_in_every_phase(self):
        for duration, phase in ((.01,'prepare'), (.06,'ready'), (.13,'contact'),
                                (.23,'coast'), (.34,'grace')):
            with self.subTest(phase=phase):
                control, _, _, elapsed = self.run_scenario(duration=duration)
                completed = [c.args[1] for c in control._log_event.call_args_list
                             if c.args[0] == 'Level Coast Duration Completed']
                self.assertEqual(completed[0]['phase'], phase)
                self.assertAlmostEqual(elapsed, duration)
                self.assertFalse(control._pid_15state_control_active)

    def test_faults_propagate_and_clear_contact_authority(self):
        for fault in ('battery', 'state', 'motor', 'sensor', 'boundary'):
            with self.subTest(fault=fault):
                control, _, _, _ = self.run_scenario(fault=fault)
                self.assertFalse(control._pid_15state_control_active)


if __name__ == '__main__':
    unittest.main()
