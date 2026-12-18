import json
import math
import unittest

import numpy as np

from cflib.crtp.crtpstack import CRTPPacket, CRTPPort

from Interaction.impulse_stop import ImpulseStop, configuration, virtual_stop
from Interaction.mission_profiles import resolve_mission_profiles
from Interaction.position_handoff import PositionHandoff
from Interaction.tests.test_position_handoff import parameters
from Interaction.post_release_firmware_control_event import (
    DISTANCE_PACKET, DISTANCE_VERSION, encode_pi_release_command, parse_pi_release_ack,
)


class ImpulseStopTests(unittest.TestCase):
    def setUp(self):
        self.stop = ImpulseStop({
            'mass_kg': .20, 'friction_decel_m_s2': 1.10,
            'max_distance_m': .65, 'boundary_margin_m': .20,
        }, .035)
        self.bounds = {axis + '_min': -1.5 for axis in 'xy'}
        self.bounds.update({axis + '_max': 1.5 for axis in 'xy'})

    def mission_with_friction(self, **friction):
        options = dict(self.stop.options)
        del options['friction_decel_m_s2']
        options.update(friction)
        return resolve_mission_profiles({
            'boundary_limits': self.bounds,
            'Interaction': {'config': {
                'behavior': 'level_coast', 'detection_method': 'model',
                'level_coast': {'coast_command_mode': 'scurve'},
                'wrench_interaction_profile': 'level_coast',
                'wrench_interaction': {
                    'force_estimator': 'specific_force',
                    'firmware_auto_brake': {'impulse_stop': options},
                },
            }},
        })

    def test_admittance_stop_uses_contact_mass_including_zt(self):
        mission = self.mission_with_friction(friction_mu=.03)
        config = mission['Interaction']['config']
        level = config['level_coast']
        level['command_mode'] = 'admittance'
        options = config['wrench_interaction']['firmware_auto_brake']['impulse_stop']
        del options['mass_kg']
        for grams in (10, 89, 178, 356, 10000):
            with self.subTest(grams=grams):
                level['admittance'] = {'target_mass_g': grams}
                resolved = configuration(mission)
                self.assertEqual(resolved['mass_kg'], grams / 1000.)
                self.assertAlmostEqual(resolved['friction_decel_m_s2'], .2943)
                self.assertNotIn('mass_kg', options)
        options['mass_kg'] = .356
        level['admittance'] = {'target_mass_g': 89}
        self.assertEqual(configuration(mission)['mass_kg'], .089)
        for grams in (None, True, 9, 89.5, 10001):
            level['admittance'] = {'target_mass_g': grams}
            with self.assertRaisesRegex(ValueError, 'target_mass_g'):
                configuration(mission)

    def test_friction_mu_gives_the_same_stop_request_as_equivalent_deceleration(self):
        mission = self.mission_with_friction(friction_mu=0.1019367991845056)
        mu_options = configuration(mission)
        self.assertEqual(mu_options['friction_decel_m_s2'], 1.)
        decel_options = configuration(self.mission_with_friction(friction_decel_m_s2=1.))
        requests = []
        for options in (mu_options, decel_options):
            stop = ImpulseStop(options, .035)
            stop.sample(0., (1., 0.))
            stop.sample(.02, (1., 0.))
            requests.append(stop.request((1., 0.), (0., 0.), self.bounds, .02))
        self.assertIsNotNone(requests[0])
        self.assertEqual(requests[0], requests[1])
        wrench = mission['Interaction']['config']['wrench_interaction']
        source_options = wrench['firmware_auto_brake']['impulse_stop']
        self.assertIn('friction_mu', source_options)
        self.assertNotIn('friction_decel_m_s2', source_options)

    def test_friction_mu_rejects_out_of_range_or_conflicting_values(self):
        for mu in (0., -0.1, 2., float('nan'), True):
            with self.subTest(mu=mu), self.assertRaisesRegex(ValueError, 'friction_mu must be in'):
                configuration(self.mission_with_friction(friction_mu=mu))
        with self.assertRaisesRegex(ValueError, 'exactly one'):
            configuration(self.mission_with_friction(friction_mu=.1, friction_decel_m_s2=1.))

    def test_impulse_projection_and_boundary_limit(self):
        for index in range(6):
            self.stop.sample(index * .02, np.array([8., 2.]))
        request = self.stop.request(np.array([0., 1.]), np.array([0., 1.22]), self.bounds, .10)
        json.dumps(request)
        self.assertAlmostEqual(request['impulse_ns'], .20)
        self.assertAlmostEqual(request['virtual_distance_m'], 1 / 2.2)
        self.assertAlmostEqual(request['virtual_stop_time_s'], 1 / 1.1)
        self.assertEqual(request['air_drag_kg_per_m'], 0.)
        self.assertAlmostEqual(request['stop_distance_m'], .08)
        self.assertEqual(request['stop_heading_rad'], math.pi / 2)
        self.assertTrue(request['pi_distance_limited'])

    def test_mass_emulation_selects_contact_policy_and_matching_log_groups(self):
        from Interaction.config import log_vars_for_mission

        mission = self.mission_with_friction(friction_mu=.03)
        config = mission['Interaction']['config']
        level = config['level_coast']
        level.update(push_mass_emulation=True, push_force_rendering={
            'constant_force_n': .04, 'stiffness_n_m': .3, 'damping_n_s_m': .15})
        impulse = config['wrench_interaction']['firmware_auto_brake']['impulse_stop']
        for mass, mode in ((.089, 'position'), (.356, 'orientation')):
            with self.subTest(mass=mass):
                impulse['mass_kg'] = mass
                resolved = resolve_mission_profiles(mission)
                options = resolved['Interaction']['config']['level_coast']
                self.assertEqual(options['command_mode'], mode)
                self.assertEqual(options['coast_command_mode'], 'scurve')
                self.assertEqual(resolve_mission_profiles(resolved), resolved)
                groups = log_vars_for_mission(resolved)
                self.assertIn('IMPULSE_STOP', groups)
                self.assertEqual('PUSH_RENDER' in groups, mass > .17)
                if mass > .17:
                    render = options['push_force_rendering']
                    self.assertAlmostEqual(render['inertia_kg'], .186)
                    for key in ('constant_force_n', 'stiffness_n_m', 'damping_n_s_m'):
                        self.assertEqual(render[key], 0.)
        self.assertEqual(level['push_force_rendering']['constant_force_n'], .04)

    def test_contact_motion_integrates_same_force_used_at_release(self):
        self.stop.start_motion((.2, .3, 1.), (0., .1, 0.), (0., 1.))
        for index in range(3):
            self.stop.sample(.02 * index, (8., .2 * index))
        position, velocity = self.stop.motion_reference(.04)
        np.testing.assert_allclose(position, [.2, .3+.1*.04+50*.04**3/6])
        np.testing.assert_allclose(velocity, [0., .14])
        np.testing.assert_allclose(self.stop.motion_assist_acceleration(.04, .4), [0., 1.])
        self.assertIsNone(self.stop.motion_assist_acceleration(.05, .4))
        request = self.stop.request((0., 1.), (.2, .3), self.bounds, .04)
        self.assertAlmostEqual(request['impulse_ns'], .008)
        self.assertAlmostEqual(request['virtual_release_speed_m_s'], velocity[1])
        self.assertIsNone(self.stop.motion_reference(.08))
        self.stop.sample(.08, (8., .4))
        self.assertIsNone(self.stop.motion_reference(.08))
        self.assertIsNone(self.stop.motion_assist_acceleration(.08, .4))
        self.assertIsNone(self.stop.request((0., 1.), (.2, .3), self.bounds, .08))
        self.stop.begin()
        self.assertIsNone(self.stop.motion_reference(.08))

    def test_air_drag_changes_distance_and_time_for_the_same_impulse(self):
        for index in range(5):
            self.stop.sample(index * .02, (0., 2.))
        request = lambda: self.stop.request((0., 1.), (0., 0.), self.bounds, .08)
        without_drag = request()
        self.stop.options['air_drag_kg_per_m'] = .5
        with_drag = request()
        self.assertEqual(with_drag['impulse_ns'], without_drag['impulse_ns'])
        self.assertAlmostEqual(with_drag['virtual_distance_m'], math.log1p(1.6 / 1.1) / 5)
        self.assertAlmostEqual(with_drag['virtual_stop_time_s'],
                               math.atan(.8 * math.sqrt(2.5 / 1.1)) / math.sqrt(2.5 * 1.1))
        self.assertLess(with_drag['stop_distance_m'], without_drag['stop_distance_m'])
        self.assertLess(with_drag['virtual_stop_time_s'], without_drag['virtual_stop_time_s'])
        self.assertEqual(virtual_stop(0., .2, 1.1, .5), (0., 0.))
        for base, tiny in zip(virtual_stop(.8, .2, 1.1, 0.), virtual_stop(.8, .2, 1.1, 1e-14)):
            self.assertAlmostEqual(base, tiny)

    def test_gap_and_new_contact(self):
        self.stop.sample(1., (1., 1.))
        self.stop.sample(1.04, (1., 1.))
        self.stop.sample(1.06, (1., 1.))
        self.assertIsNone(self.stop.request((1., 0.), (0., 0.), self.bounds, 1.06))
        self.stop.begin()
        self.stop.sample(2., (1., 1.))
        self.stop.sample(2.02, (1., 1.))
        self.assertIsNotNone(self.stop.request((1., 0.), (0., 0.), self.bounds, 2.02))
        self.assertIsNone(self.stop.request((1., 0.), (0., 0.), self.bounds, 2.08))

    def test_capture_stays_at_planned_goal(self):
        handoff = PositionHandoff(parameters(), {}, {})

        def update(t, x, goal=None):
            return handoff.update(position=(x, 0, 1), velocity=(0, 0, 0),
                attitude_rpy=(0, 0, 0), angular_velocity=(0, 0, 0),
                motion_position=(x, 0, 1), motion_velocity=(0, 0, 0),
                timestamp=t, motion_time=t, height=1, incoming_rp_deg=(0, 0),
                goal_m=goal)

        first, _ = update(0., .25, (.20, 0, 1))
        self.assertAlmostEqual(first[0], .25)
        for tick in range(1, 71):
            target, status = update(tick / 100, .25)
        self.assertLess(target[0], .25)
        self.assertFalse(status['position_handoff_complete'])

        for tick in range(71, 91):
            _, status = update(tick / 100, .216)
        self.assertFalse(status['position_handoff_complete'])

        for tick in range(91, 99):
            _, status = update(tick / 100, .208)
        self.assertFalse(status['position_handoff_complete'])
        update(.99, .216)
        for tick in range(100, 109):
            _, status = update(tick / 100, .208)
        self.assertFalse(status['position_handoff_complete'])
        _, status = update(1.11, .208)

        self.assertTrue(status['position_handoff_complete'])
        self.assertEqual(status['position_handoff_anchor_m'], [.20, 0, 1.])

    def test_distance_ack_matches_full_release(self):
        options = dict(session_id=41, sequence=3, arduino_sample_ms=0,
                       pi_receive_monotonic_ns=1000, send_monotonic_ns=2000)
        data, _ = encode_pi_release_command(**options, distance_request=(.24, .65, 1.2))
        self.assertEqual(len(data), 28)
        self.assertEqual(DISTANCE_PACKET.unpack(data)[1], DISTANCE_VERSION)
        packet = CRTPPacket()
        packet.set_header(CRTPPort.SETPOINT_HL, 0)
        packet.data = data + b'\x00'
        self.assertTrue(parse_pi_release_ack(packet, request_payload_hex=data.hex(),
                                            ack_receive_monotonic_ns=3000)['event_queued_by_firmware'])
        stale, _ = encode_pi_release_command(**options, distance_request=(.25, .65, 1.2))
        self.assertIsNone(parse_pi_release_ack(packet, request_payload_hex=stale.hex(),
                                              ack_receive_monotonic_ns=3000))
        with self.assertRaises(ValueError):
            encode_pi_release_command(**options, distance_request=(.75, .65, 1.2))
