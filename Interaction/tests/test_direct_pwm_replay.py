import math
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from cflib.crtp.crtpstack import CRTPPort

from Interaction.direct_pwm_replay import DirectPwmReplay, configuration, prepare, send


def config():
    return {
        'behavior': 'level_coast', 'detection_method': 'model',
        'level_coast': {'command_mode': 'orientation', 'push_mass_emulation': True,
                       'direct_pwm_replay': {'profile': 'slide10_push1', 'torque_to_pwm_ratio': 8.}},
        'wrench_interaction': {'mass': .178, 'force_estimator': 'specific_force', 'state_source': 'onboard',
                               'firmware_auto_brake': {'impulse_stop': {'mass_kg': .356}}},
    }


def settings():
    return configuration(config(), {'airframe_mass_kg': .178, 'max_force_n': .607, 'max_tilt_deg': 20.})


class DirectPwmReplayTests(unittest.TestCase):
    def update(self, replay, now, sample_time=None, **overrides):
        args = dict(now=now, sample_time=now if sample_time is None else sample_time,
                    age_s=.005, force_n=.2, direction=(0., 1.), yaw=0., valid=True)
        replay.update(**(args | overrides))

    def test_profile_requires_validated_calibration_and_heavy_mass(self):
        cfg = config()
        renderer = {'airframe_mass_kg': .178, 'max_force_n': .607, 'max_tilt_deg': 20.}
        self.assertEqual(configuration(cfg, renderer)['profile'], 'slide10_push1')
        cfg['level_coast']['direct_pwm_replay'].pop('torque_to_pwm_ratio')
        with self.assertRaisesRegex(ValueError, 'calibrated'):
            configuration(cfg, renderer)
        cfg['level_coast']['direct_pwm_replay']['torque_to_pwm_ratio'] = 8.
        cfg['wrench_interaction']['firmware_auto_brake']['impulse_stop']['mass_kg'] = .089
        with self.assertRaisesRegex(ValueError, '356 g'):
            configuration(cfg, renderer)
        cfg['level_coast'].pop('direct_pwm_replay')
        self.assertIsNone(configuration(cfg, renderer))

    def test_arming_checks_capability_and_disables_before_writing(self):
        param = Mock()
        param.toc.toc = {'pushRender': dict.fromkeys(('pwmVersion', 'pwmEnabled', 'pwmNmToRatio', 'pwmTrimNm'))}
        cf = SimpleNamespace(param=param)
        calls = Mock()
        calls.attach_mock(param.set_value, 'set')
        with patch('Interaction.direct_pwm_replay.confirm_firmware_mode_parameters') as confirm:
            calls.attach_mock(confirm, 'confirm')
            prepare(cf, settings())
        self.assertEqual(calls.mock_calls[1].args, ('pushRender.pwmEnabled', '0'))
        self.assertEqual(calls.mock_calls[2].kwargs['expected'], {'pushRender.pwmEnabled': 0})
        self.assertEqual(calls.mock_calls[-2].args, ('pushRender.pwmEnabled', '1'))
        self.assertIsInstance(cf._direct_pwm_replay, DirectPwmReplay)

    def test_replay_uses_archive_and_caps_thrust(self):
        replay = DirectPwmReplay(settings())
        self.update(replay, 0.)
        self.assertEqual(replay.command(0.), (0., 1, 1))
        self.update(replay, .02)
        self.update(replay, .03)
        demand, session, sequence = replay.command(.03)
        self.assertEqual(demand, .607)
        self.assertEqual((session, sequence), (1, 2))
        self.assertAlmostEqual(replay.diagnostics()['direct_pwm_replay_reference_N'], 2 * .660676328394)
        self.assertIsNone(replay.command(.25))
        self.assertEqual(replay.status, 'complete')
        replay.reset()
        self.update(replay, 1.)
        self.assertEqual(replay.command(1.), (0., 2, 1))

    def test_stale_force_or_axis_inhibits_same_contact(self):
        replay = DirectPwmReplay(settings())
        self.update(replay, 0.)
        self.update(replay, .02, sample_time=0.)
        self.assertIsNone(replay.command(.036))
        self.assertEqual(replay.status, 'stale_force')
        self.update(replay, .037)
        self.assertIsNone(replay.command(.037))
        replay.reset()
        self.update(replay, 1., yaw=math.radians(11.))
        self.assertIsNone(replay.command(1.))
        self.assertEqual(replay.status, 'push_axis_outside_roll_envelope')
        replay.reset()
        self.update(replay, 2., yaw=math.pi)
        self.assertIsNotNone(replay.command(2.))
        self.update(replay, 2.01, valid=False)
        self.assertIsNone(replay.command(2.01))

    def test_wire_matches_extended_type_12(self):
        packets = []
        send(SimpleNamespace(send_packet=packets.append), (0., 1.), .8, .607, 3, 4)
        packet, = packets
        self.assertEqual((packet.port, packet.channel), (CRTPPort.COMMANDER_GENERIC, 0))
        kind, dx, dy, height, thrust, session, sequence = struct.unpack('<BffffHH', packet.data)
        self.assertEqual((kind, dx, dy, session, sequence), (12, 0., 1., 3, 4))
        self.assertAlmostEqual(height, .8)
        self.assertAlmostEqual(thrust, .607)
        with self.assertRaises(ValueError):
            send(SimpleNamespace(send_packet=packets.append), (0., 1.), .8, -.1, 3, 4)
