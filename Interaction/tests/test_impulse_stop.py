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
        for tick in range(71, 151):
            _, status = update(tick / 100, .20)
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
