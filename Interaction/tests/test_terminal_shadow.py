from copy import deepcopy
import unittest

from Interaction.config import log_vars_for_mission
from Interaction.mission_profiles import resolve_mission_profiles
from Interaction.terminal_shadow import LOG_FIELDS, PARAMETER, requested
from Interaction.tests.test_mission_profiles import mission


def configured_mission(enabled=None):
    raw = mission()
    config = raw['Interaction']['config']
    config['level_coast']['coast_command_mode'] = 'scurve'
    if enabled is not None:
        config['wrench_interaction'] = {'firmware_auto_brake': {'terminal_shadow': enabled}}
    return resolve_mission_profiles(raw)


class TerminalShadowTests(unittest.TestCase):
    def test_opt_in_adds_logs_and_preserves_flight_configuration(self):
        ordinary = configured_mission()
        shadow = configured_mission(True)
        self.assertFalse(requested(ordinary))
        self.assertTrue(requested(shadow))
        old = log_vars_for_mission(ordinary)
        new = log_vars_for_mission(shadow)
        self.assertEqual(set(new) - set(old), set(LOG_FIELDS))
        self.assertEqual({name: new[name] for name in old}, old)
        self.assertIn('POSITION_HANDOFF', new)
        stripped = deepcopy(shadow)
        brake = stripped['Interaction']['config']['wrench_interaction']['firmware_auto_brake']
        self.assertEqual(brake['analytic_profile']['tail_s'], 1.2)
        self.assertFalse(brake['hold_gate'])
        del brake['terminal_shadow']
        self.assertEqual(ordinary, stripped)
        sizes = {'uint32_t': 4, 'uint16_t': 2, 'int16_t': 2, 'uint8_t': 1}
        for name, (period, fields) in LOG_FIELDS.items():
            self.assertGreaterEqual(period, 10)
            self.assertLessEqual(sum(sizes[kind] for _, kind in fields), 26, name)

    def test_wrong_type_or_missing_capture_rejected(self):
        with self.assertRaisesRegex(ValueError, 'boolean'):
            log_vars_for_mission(configured_mission('true'))
        resolved = configured_mission(True)
        resolved['Interaction']['config']['level_coast']['position_handoff'] = {'enabled': False}
        with self.assertRaisesRegex(ValueError, 'Position Capture'):
            log_vars_for_mission(resolved)


    def test_preflight_requires_support_and_readbacks_mode(self):
        from Interaction.tests.test_firmware_stop_request import StopRequestTests, controller

        fixture = StopRequestTests()
        control = controller()
        control.args.controller_type = 'pid'
        control.mission = configured_mission(True)
        control.prepare_firmware_auto_brake()
        params = fixture.params(control)
        params.toc.toc['hlCommander']['pRelHoldG'] = None
        with self.assertRaisesRegex(RuntimeError, 'pRelTermSh'):
            fixture.setup(control)
        params.set_value.assert_not_called()

        params.toc.toc['hlCommander']['pRelTermSh'] = None
        fixture.setup(control)
        self.assertEqual(params.replies[PARAMETER], '1')
        self.assertIn(PARAMETER, params.requested)
        self.assertEqual(params.replies['hlCommander.pRelHoldG'], '0')
        self.assertEqual(params.replies['hlCommander.pRelTail'], '1.2')

        control.mission = configured_mission(False)
        control.prepare_firmware_auto_brake()
        params.requested.clear()
        fixture.setup(control)
        self.assertEqual(params.replies[PARAMETER], '0')
        self.assertIn(PARAMETER, params.requested)


if __name__ == '__main__':
    unittest.main()
