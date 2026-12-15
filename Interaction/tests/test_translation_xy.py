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
            for tag in ('bolt-fcyld-26121506', 'bolt-fcyld-26121507'):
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
