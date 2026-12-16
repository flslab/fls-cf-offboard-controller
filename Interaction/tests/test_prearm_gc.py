from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from controller import Controller


class PrearmGCTests(unittest.TestCase):
    def setUp(self):
        self.ctrl = SimpleNamespace(
            args=SimpleNamespace(ground_test=False, skip_arm=False),
            _translation_admittance={'target_mass_g': 356, 'yield_threshold_n': .356},
            cf=Mock(), log_manager=Mock(), verify_firmware_pid_reset_ready=Mock(),
            verify_contact_attitude_final_prearm_ready=Mock())
        self.order = []
        self.ctrl.cf.platform.send_arming_request.side_effect = lambda enabled: self.order.append('arm')
        self.ctrl.verify_contact_attitude_final_prearm_ready.side_effect = lambda: self.order.append('check')
        self.gc = self.enter_patch('controller.gc')
        self.gc.collect.side_effect = lambda gen: self.order.append('collect') or 7
        self.enter_patch('controller.time.sleep')
        self.enter_patch('Interaction.translation_admittance.TranslationAdmittance.prepare').side_effect = (
            lambda: self.order.append('prepare'))

    def enter_patch(self, target):
        p = patch(target)
        self.addCleanup(p.stop)
        return p.start()

    def test_collect_once_before_final_checks(self):
        with patch('controller.time.monotonic', side_effect=[1., 1.125]):
            Controller.arm(self.ctrl)
        self.gc.collect.assert_called_once_with(2)
        self.gc.disable.assert_not_called()
        self.assertEqual(self.order, ['collect', 'prepare', 'check', 'arm'])
        event = self.ctrl.log_manager.add_log_entry.call_args_list[0]
        self.assertEqual(event.kwargs['name'], 'Pre-arm GC2')
        self.assertEqual(event.args[1]['duration_ms'], 125.)
        self.assertEqual(event.args[1]['collected'], 7)

    def test_skipped_and_unrelated_missions(self):
        self.ctrl.args.skip_arm = True
        Controller.arm(self.ctrl)
        self.ctrl.args.skip_arm = False
        self.ctrl.args.ground_test = True
        Controller.arm(self.ctrl)
        self.assertFalse(self.order)
        self.ctrl.args.ground_test = False
        self.ctrl._translation_admittance = None
        Controller.arm(self.ctrl)
        self.gc.collect.assert_not_called()
        self.assertEqual(self.order, ['check', 'arm'])

    def test_failed_preflight_still_blocks_arm(self):
        self.ctrl.verify_firmware_pid_reset_ready.side_effect = RuntimeError('invalid reset')
        with self.assertRaisesRegex(RuntimeError, 'invalid reset'):
            Controller.arm(self.ctrl)
        self.ctrl.cf.platform.send_arming_request.assert_not_called()
