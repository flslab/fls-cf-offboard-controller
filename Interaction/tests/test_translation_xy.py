import math
import unittest
from unittest.mock import Mock, patch

from Interaction.translation_admittance import TranslationAdmittance
from Interaction import fc_kid_active as kid


class TranslationXYTests(unittest.TestCase):
    def setUp(self):
        self.a = TranslationAdmittance(Mock(), Mock(), {})

    def test_xy_firmware_tags_require_same_v10_layout(self):
        blocks = {kid.GROUP: {'fcKid.yieldN': {}}, kid.DIAG_GROUP: {}, kid.MIX_GROUP: {}}
        with patch.object(kid, 'log_blocks', return_value=blocks), \
                patch.object(kid, 'confirm_firmware_mode_parameters', return_value={}) as confirm:
            for tag in ('bolt-fcyld-26121506', 'bolt-fcyld-26121507', 'bolt-fcyld-26121508'):
                with self.subTest(tag=tag), patch.object(kid, 'firmware_tag', return_value=tag):
                    self.assertEqual(kid.verify_board(self.a.cf)['image_tag'], tag)
                    self.assertEqual(confirm.call_args.kwargs['expected']['fcKid.version'], 10)
            with patch.object(kid, 'firmware_tag', return_value='bolt-fcyld-unknown'):
                with self.assertRaises(RuntimeError):
                    kid.verify_board(self.a.cf)

    def test_all_azimuths_and_yaw(self):
        for yaw in (0., math.pi / 2, -2.631):
            for code in range(1, 36001):
                t = yaw + math.radians((code - 1) / 100)
                self.assertTrue(self.a.select_direction((math.cos(t), math.sin(t)), yaw))
                self.assertEqual(self.a.axis_code, code)

    def test_unknown_direction(self):
        for d in (None, (0,0), (float('nan'),1), (1,float('inf'))):
            self.assertFalse(self.a.select_direction(d, 0))
            with self.assertRaises(RuntimeError):
                self.a.begin()

    def test_v9_stays_roll_only(self):
        self.a.push_param = kid.PUSH_PARAM
        self.assertFalse(self.a.select_direction((1,0), 0))
        self.assertFalse(self.a.select_direction((0,-1), 0))
        self.assertTrue(self.a.select_direction((0,1), 0))
        self.assertEqual(self.a.axis_code, 1)

    @patch('Interaction.translation_admittance.confirm_firmware_mode_parameters')
    def test_rearm(self, confirm):
        for direction,code in [((1,0),1),((0,-1),27001),((-1,-1),22501)]:
            self.assertTrue(self.a.select_direction(direction,0))
            self.a.begin()
            self.a.cf.param.set_value.assert_called_with('fcKid.pushXY', str(code))
            self.assertEqual(confirm.call_args.kwargs['expected']['fcKid.pushXY'], code)
            with self.assertRaises(RuntimeError):
                self.a.select_direction((0,1),0)
            self.a.release()
            self.a.cf.param.set_value.assert_called_with('fcKid.pushXY','0')

    @patch('Interaction.translation_admittance.confirm_firmware_mode_parameters')
    def test_abort_requires_confirmed_inactive_kid(self, confirm):
        for code in [1, 2, 3, 5, 6, 7, 9, 10, 11, 12, 13]:
            with self.subTest(code=code):
                a = TranslationAdmittance(Mock(), Mock(), {})
                a.enabled = a.push = True
                a.axis_code = 9001
                event = Mock()
                row = {'fcKid.phase': 5, 'fcKid.reason': code, 'fcKid.active': 0}
                a.handle_abort(row, event, 'contact')
                self.assertEqual(event.call_args_list[0].args[1]['sample'], row)
                self.assertTrue(a.fallback)
                self.assertFalse(a.push)
                self.assertEqual(confirm.call_args.kwargs['expected'], {kid.MODE: 0, kid.XY_PUSH_PARAM: 0})
                with self.assertRaises(RuntimeError):
                    a.begin()
                a.cf.param.get_value.return_value = '0'
                with patch.object(kid, 'fresh', return_value=row):
                    self.assertEqual(a.sample(), row)
                with patch.object(kid, 'fresh', return_value={'fcKid.phase': 2, 'fcKid.active': 1}):
                    with self.assertRaises(RuntimeError):
                        a.sample()

    @patch('Interaction.translation_admittance.confirm_firmware_mode_parameters')
    def test_uncertain_abort_still_stops(self, confirm):
        for code, active in [(4, 0), (5, 1), (8, 0), (99, 0)]:
            event = Mock()
            with self.assertRaises(RuntimeError):
                self.a.handle_abort({'fcKid.reason': code, 'fcKid.active': active}, event, 'contact')
            event.assert_called_once()
        confirm.assert_not_called()
        confirm.side_effect = RuntimeError('mode timeout')
        with self.assertRaisesRegex(RuntimeError, 'mode timeout'):
            self.a.handle_abort({'fcKid.reason': 5, 'fcKid.active': 0}, Mock(), 'contact')
        self.assertFalse(self.a.fallback)
