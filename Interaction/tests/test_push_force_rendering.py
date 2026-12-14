import struct
from types import SimpleNamespace
import unittest

from cflib.crtp.crtpstack import CRTPPort

from Interaction.push_force_rendering import configuration, prepare, send


class PushForceRenderingTests(unittest.TestCase):
    def test_push_packet_uses_generic_commander_world_xy(self):
        packets = []
        send(SimpleNamespace(send_packet=packets.append), (-.6, .8), 1.1)

        packet, = packets
        self.assertEqual(packet.port, CRTPPort.COMMANDER_GENERIC)
        self.assertEqual(packet.channel, 0)
        kind, dx, dy, height = struct.unpack('<Bfff', packet.data)
        self.assertEqual(kind, 12)
        self.assertAlmostEqual(dx, -.6)
        self.assertAlmostEqual(dy, .8)
        self.assertAlmostEqual(height, 1.1)

    def test_rejects_invalid_force_terms_and_position_priority(self):
        self.assertIsNone(configuration({'command_mode': 'position'}))
        values = {'constant_force_n': .04, 'inertia_kg': .02}
        self.assertEqual(configuration({'command_mode': 'orientation',
                                         'push_force_rendering': values})['inertia_kg'], .02)
        with self.assertRaises(ValueError):
            configuration({'command_mode': 'position', 'push_force_rendering': values})
        for invalid in ({}, {'constant_force_n': float('nan')}, {'inertia_kg': True}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                configuration({'command_mode': 'orientation', 'push_force_rendering': invalid})

    def test_twenty_degree_mode_requires_new_firmware_capability(self):
        settings = configuration({
            'command_mode': 'orientation',
            'push_force_rendering': {'constant_force_n': .04, 'max_tilt_deg': 20.},
        })
        self.assertEqual(settings['max_tilt_deg'], 20.)
        old_toc = {name: None for name in (
            'version', 'enabled', 'mass', 'force', 'stiffness', 'damping',
            'inertia', 'forceMax', 'lateralKp', 'lateralKd', 'tiltMax',
        )}
        cf = SimpleNamespace(param=SimpleNamespace(toc=SimpleNamespace(toc={'pushRender': old_toc})))
        with self.assertRaisesRegex(RuntimeError, 'pushRender.tiltCap'):
            prepare(cf, settings)
        with self.assertRaises(ValueError):
            configuration({
                'command_mode': 'orientation',
                'push_force_rendering': {'constant_force_n': .04, 'max_tilt_deg': 20.1},
            })
