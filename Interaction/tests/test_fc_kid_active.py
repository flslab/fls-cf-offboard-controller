"""Offline only. No Crazyflie drivers or real commands."""
import io
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import yaml

from Interaction import fc_kid_active as kid
from Interaction.mission_profiles import resolve_mission_profiles


class HoldTest(unittest.TestCase):
    target = (.6, -.8, 1., 0.)

    def setUp(self):
        self.now = 0.
        self.at = None
        self.mode = '0'
        self.vel = 0.
        self.stale = False
        self.writes = []
        self.positions = []
        self.phase = lambda dt: 1 if dt < .45 else 2 if dt < .60 else 3 if dt < .9 else 4
        path = Path(kid.__file__).parent / 'examples' / 'fc_kid_active_lb12.yaml'
        mission = resolve_mission_profiles(yaml.safe_load(path.read_text()))
        args = NS(interaction=True, orchestrated=True, drone_id='lb12', vicon=True,
                  controller_type='pid', skip_arm=False, skip_takeoff=False,
                  skip_landing=False, ground_test=False, droneless=False)
        self.c = NS(mission=mission, missions=[mission], args=args, uri='usb://0',
                    log_manager=self, cf=NS(param=self), ll_commander=self, _safe_sleep=self.sleep)
        clock = patch.object(kid, 'time', NS(time=lambda: self.now, monotonic=lambda: self.now))
        clock.start()
        self.addCleanup(clock.stop)
        verify = patch.object(kid, 'verify_board')
        self.verify = verify
        verify.start().return_value = {'fcKid.version': 1}
        self.addCleanup(verify.stop)

    def sleep(self, seconds):
        self.now += seconds

    def get_latest_group_log_time(self, name):
        return self.now - (.15 if self.stale else 0.)

    def get_latest_group_log_data(self, group):
        if group == kid.GROUP:
            phase = 0 if self.at is None else self.phase(self.now-self.at)
            return {'fcKid.phase': phase, 'fcKid.reason': 4 if phase == 5 else 0,
                    'fcKid.active': int(phase in (2, 3))}
        if group == 'POS_ACC':
            return dict(zip(('stateEstimate.'+x for x in 'xyz'), self.target))
        self.assertEqual(group, 'VEL_ORI')
        return {'stateEstimate.vx': 0., 'stateEstimate.vy': self.vel,
                'stateEstimate.vz': 0., 'stateEstimate.roll': 0., 'stateEstimate.pitch': 0.}

    def send_position_setpoint(self, *args):
        self.positions.append(args)

    def set_value(self, key, value):
        self.assertEqual(key, 'fcKid.mode')
        self.mode = value
        self.writes.append(value)
        if value == '2':
            self.at = self.now

    def get_value(self, key):
        self.assertEqual(key, 'fcKid.mode')
        return self.mode

    def hold(self):
        kid.preflight(self.c)
        flight = self.c.mission['drones']['lb12']
        kid.run_hold(self.c, flight['target'], flight['delta_t'])

    def test_selection_depends_on_yaml_behavior(self):
        self.c.mission['name'] = 'renamed'
        self.assertTrue(kid.requested(self.c.mission))
        cfg = self.c.mission['Interaction']['config']
        cfg['behavior'] = 'prev'
        with self.assertRaises(ValueError):
            kid.requested(self.c.mission)
        del cfg['fc_kid']
        self.assertFalse(kid.requested(self.c.mission))
        cfg.update(behavior='level_coast', level_coast={'push_mass_emulation': True})
        self.assertFalse(kid.requested(self.c.mission))

    def test_download_and_routing_use_fc_hold_only(self):
        from controller import Controller
        owner = Controller.__new__(Controller)
        owner.args = self.c.args
        owner.args.intractable_illumination = owner.args.crazysim = False
        owner.uri = self.c.uri
        owner.manifest = {'mission': {'require_handshake': False}, 'controller': {
            'ip': '192.0.2.1', 'http_port': 8000, 'mission_file': 'fc_kid_active_lb12.yaml'}}
        content = io.BytesIO(yaml.safe_dump(self.c.mission).encode())
        with patch('controller.urllib.request.urlopen', return_value=content):
            owner.download_mission_config()
        self.assertTrue(owner._fc_kid_active)
        owner.use_flowdeck = False
        owner.init_coord, owner.mocap, owner.led = [0.6, -1., .24], None, None
        owner.hl_commander, owner.ll_commander, owner._safe_sleep = Mock(), Mock(), Mock()
        owner._compute_viewpoint_transform = Mock(return_value=None)
        owner._compute_reference_offset = Mock(return_value=[0., 0., 0.])
        owner.viewpoint_offsets, owner.reference_offsets = [], []
        owner.animation_start_times, owner.animation_stop_times = [], []
        with patch('controller.InteractionsControl') as detector, patch.object(kid, 'run_hold') as hold:
            owner.interation_switch()
        detector.assert_not_called()
        hold.assert_called_once_with(owner, self.target, 15.)
        owner.ll_commander.send_notify_setpoint_stop.assert_called_once()

    def test_offset_defaults_and_sign(self):
        cfg = self.c.mission['Interaction']['config']
        self.assertEqual(cfg['fc_kid']['imu_from_com_m'], [.00331, .00509, -.02272])
        del cfg['fc_kid']
        self.assertTrue(kid.requested(self.c.mission))
        for offset in ([0., 0., 0.], [-.00331, -.00509, .02272], [3.31, 5.09, -22.72]):
            cfg['fc_kid'] = {'imu_from_com_m': offset}
            with self.assertRaisesRegex(ValueError, 'IMU offset'):
                self.hold()
        cfg['fc_kid'] = {'target_mass_g': 170}
        with self.assertRaisesRegex(ValueError, '356 g'):
            self.hold()
        self.assertFalse(self.writes or self.positions)

    def test_one_active_push_fixed_target_and_no_retrigger(self):
        self.hold()
        self.assertEqual(self.writes, ['2', '0'])
        self.assertGreaterEqual(self.at, .5)
        self.assertGreaterEqual(self.now-self.at, 1.9)
        self.assertEqual(set(self.positions), {self.target})
        with self.assertRaisesRegex(RuntimeError, 'preflight'):
            kid.run_hold(self.c, self.target, 15.)
        self.assertEqual(self.writes, ['2', '0'])

    def test_timeout_without_contact(self):
        self.phase = lambda dt: 1
        self.hold()
        self.assertTrue(14. <= self.now-self.at < 14.1)
        self.assertEqual(self.writes, ['2', '0'])

    def test_unsettled_or_stale_does_not_enable(self):
        self.vel = .09
        with self.assertRaisesRegex(RuntimeError, 'steady'):
            self.hold()
        self.stale = True
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.hold()
        self.assertFalse(self.writes)

    def test_abort_in_active_mode_turns_off(self):
        self.phase = lambda dt: 5
        with self.assertRaisesRegex(RuntimeError, 'reason=4'):
            self.hold()
        self.assertEqual(self.writes, ['2', '0'])

    def test_diagnostic_toc_and_image_must_match(self):
        self.verify.stop()
        cf = NS(log=NS(toc=NS(toc={'fcKid': {}})), param=Mock())
        self.assertEqual(set(kid.log_blocks(cf)), {kid.GROUP})
        cf.log.toc.toc['fcKid']['comV'] = object()
        diag = kid.log_blocks(cf)[kid.DIAG_GROUP]
        self.assertLessEqual(sum(4 if v['type'] == 'float' else 1
                                 for k,v in diag.items() if k != 'log_period_ms'), 26)
        self.assertIn('fcKid.followWhy', diag)
        with patch.object(kid, 'firmware_tag', return_value=kid.TAG), self.assertRaises(RuntimeError):
            kid.verify_board(cf)
        with patch.object(kid, 'firmware_tag', return_value=kid.DIAG_TAG), \
                patch.object(kid, 'confirm_firmware_mode_parameters') as check:
            kid.verify_board(cf)
            self.assertEqual(check.call_args.kwargs['expected']['fcKid.version'], 2)

    def test_reserve_usb_bandwidth_only_for_diagnostic_image(self):
        cf = NS(log=NS(toc=NS(toc={'fcKid': {}})))
        groups = {name: {'log_period_ms': 10} for name in ('POS_VEL_CTL', 'ATT_RATE_CTL', 'VEL_ORI')}
        old = kid.mission_logs(cf, groups)
        cf.log.toc.toc['fcKid']['comV'] = object()
        new = kid.mission_logs(cf, groups)
        for name in ('POS_VEL_CTL', 'ATT_RATE_CTL'):
            self.assertEqual(groups[name]['log_period_ms'], 10)
            self.assertEqual(old[name]['log_period_ms'], 10)
            self.assertEqual(new[name]['log_period_ms'], 50)
        self.assertEqual(new['VEL_ORI']['log_period_ms'], 10)
        self.assertEqual(new[kid.GROUP]['log_period_ms'], 2)
        self.assertEqual(new[kid.DIAG_GROUP]['log_period_ms'], 2)

    def test_force_cap_image_requires_the_new_thresholds(self):
        self.verify.stop()
        cf = NS(log=NS(toc=NS(toc={'fcKid': {'comV': object()}})), param=Mock())
        with patch.object(kid, 'firmware_tag', return_value=kid.CAP_TAG), \
                patch.object(kid, 'confirm_firmware_mode_parameters') as check:
            kid.verify_board(cf)
            expected = check.call_args.kwargs['expected']
            self.assertEqual(expected['fcKid.version'], 3)
            self.assertEqual(expected['fcKid.capN'], 1.26)
            self.assertEqual(expected['fcKid.maxV'], 1.5)
            self.assertEqual(expected['fcKid.maxRate'], 30.)
            self.assertEqual(expected['fcKid.mode'], 0)

    def test_admittance_requires_matching_firmware_and_yaml(self):
        kid.verify_board.return_value = {'fcKid.version': 5}
        with self.assertRaisesRegex(RuntimeError, 'controller mismatch'):
            kid.preflight(self.c)
        path = Path(kid.__file__).parent / 'examples' / 'fc_admittance_lb12.yaml'
        self.c.mission = resolve_mission_profiles(yaml.safe_load(path.read_text()))
        self.c.missions = [self.c.mission]
        kid.verify_board.return_value = {'fcKid.version': 3}
        with self.assertRaisesRegex(RuntimeError, 'controller mismatch'):
            kid.preflight(self.c)
        self.assertFalse(self.c._fc_kid_preflight_passed)
        kid.verify_board.return_value = {'fcKid.version': 5}
        with patch.object(kid, 'fresh', return_value={'fcKid.phase':0,'fcKid.reason':0,'fcKid.active':0}):
            kid.preflight(self.c)
        self.assertTrue(self.c._fc_kid_preflight_passed)
        self.c.mission['Interaction']['config']['fc_kid']['controller']='typo'
        with self.assertRaises(ValueError):
            kid.requested(self.c.mission)

    def test_admittance_log_schema(self):
        self.verify.stop()
        fields = dict.fromkeys(['comV','prep','returns',*kid.MIX_FIELDS,*kid.ADM_FIELDS])
        cf = NS(log=NS(toc=NS(toc={'fcKid': fields})), param=Mock())
        with patch.object(kid,'firmware_tag',return_value=kid.ADM_TAG), patch.object(
                kid,'confirm_firmware_mode_parameters') as check:
            kid.verify_board(cf)
            self.assertEqual(check.call_args.kwargs['expected']['fcKid.version'],5)
            log = kid.log_blocks(cf)[kid.GROUP]
            self.assertNotIn('fcKid.targetN',log)
            self.assertIn('fcKid.virtV',log)
            self.assertEqual(sum({'float':4,'uint8_t':1,'uint16_t':2}[v['type']]
                                 for k,v in log.items() if k!='log_period_ms'),26)
            del fields['virtV']
            with self.assertRaises(RuntimeError):
                kid.verify_board(cf)

    def test_roll_image_checks_snapshot_layout(self):
        self.verify.stop()
        fields = dict.fromkeys(['comV', 'prep', 'returns', *kid.MIX_FIELDS])
        cf = NS(log=NS(toc=NS(toc={'fcKid': fields})), param=Mock())
        with patch.object(kid, 'firmware_tag', return_value=kid.ROLL_TAG), \
                patch.object(kid, 'confirm_firmware_mode_parameters') as check:
            kid.verify_board(cf)
            expected = check.call_args.kwargs['expected']
            self.assertEqual(expected['fcKid.version'], 4)
            self.assertEqual(expected['fcKid.capN'], 1.26)
            sizes = dict(uint8_t=1, uint16_t=2, float=4, uint32_t=4, int32_t=4, int16_t=2)
            for block in kid.log_blocks(cf).values():
                self.assertLessEqual(sum(sizes[v['type']] for k,v in block.items()
                                         if k != 'log_period_ms'), 26)
            del fields['base1']
            with self.assertRaises(RuntimeError):
                kid.verify_board(cf)

    def test_speed_abort_is_distinct_from_hand_velocity(self):
        self.phase = lambda dt: 5
        def packets(group):
            if group == kid.DIAG_GROUP:
                return {'fcKid.comV': .601, 'fcKid.followWhy': 0}
            data = HoldTest.get_latest_group_log_data(self, group)
            if data.get('fcKid.phase') == 5:
                data['fcKid.reason'] = 9
            return data
        with patch.object(kid, 'verify_board', return_value={'fcKid.version': 2}), \
                patch.object(self, 'get_latest_group_log_data', side_effect=packets), \
                self.assertRaisesRegex(RuntimeError, 'reason=9 .*CoM speed'):
            self.hold()
        self.assertEqual(self.writes, ['2', '0'])

    def test_lost_logs_turn_off(self):
        def lose_logs(dt):
            self.stale = True
            return 1
        self.phase = lose_logs
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.hold()
        self.assertEqual(self.writes, ['2', '0'])

    def test_no_acknowledgement_turns_off(self):
        self.phase = lambda dt: 0
        with self.assertRaisesRegex(RuntimeError, 'not ready'):
            self.hold()
        self.assertEqual(self.writes, ['2', '0'])

    def test_shadow_mode_rejected(self):
        with patch.object(self, 'get_value', return_value='1'):
            with self.assertRaisesRegex(RuntimeError, 'not confirmed'):
                self.hold()
        self.assertEqual(self.writes, ['2', '0'])

    def test_bad_launch_never_streams(self):
        for flag in ('skip_arm', 'skip_takeoff', 'skip_landing', 'ground_test', 'droneless'):
            with patch.object(self.c.args, flag, True), self.assertRaises(ValueError):
                self.hold()
        with patch.object(self.c, 'uri', 'radio://0'), self.assertRaises(ValueError):
            self.hold()
        self.c.mission['Interaction']['config']['level_coast'] = {}
        with self.assertRaises(ValueError):
            self.hold()
        self.assertFalse(self.writes or self.positions)


if __name__ == '__main__':
    unittest.main()
