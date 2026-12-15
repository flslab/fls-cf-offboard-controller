"""Offline tests for the LB12 force-gated controller and its mission files."""
from pathlib import Path
from types import SimpleNamespace as NS
import io
import unittest
from unittest.mock import Mock, patch

import yaml

from Interaction import fc_kid_active as kid
from Interaction.mission_profiles import resolve_mission_profiles


def mission(mass):
    path = Path(kid.__file__).parent / 'examples' / f'fc_yield_{mass}g_lb12.yaml'
    return resolve_mission_profiles(yaml.safe_load(path.read_text()))


class YieldTest(unittest.TestCase):
    def setUp(self):
        self.now, self.enabled = 0., None
        self.writes, self.setpoints = [], []
        self.values = {kid.MODE: '0', kid.MASS_PARAM: '0', kid.YIELD_PARAM: '0'}
        self.delay_ms = 88
        self.callbacks = {}
        self.board = {'cpu.id0': 1704004, 'cpu.id1': 825577738, 'cpu.id2': 892548407,
                      'system.selftestPassed': 1, 'fcKid.version': kid.YIELD_VERSION, 'fcKid.gateN': .025,
                      'pushRender.pwmEnabled': 0, 'colAv.enable': 0, **kid.CAP_SETTINGS}
        fields = ('phase reason active forceN yieldN handV cmdV torqueNm clips yielded '
                  'comV padV residualN rateSq threshold phase reason handValid yieldMs '
                  'followWhy massG').split()
        self.toc = dict.fromkeys([*fields, *kid.MIX_FIELDS])
        self.cf = NS(log=NS(toc=NS(toc={'fcKid': self.toc})), param=self)
        args = NS(interaction=True, orchestrated=True, drone_id='lb12', vicon=True,
                  controller_type='pid', skip_arm=False, skip_takeoff=False,
                  skip_landing=False, ground_test=False, droneless=False)
        self.c = NS(args=args, uri='usb://0', log_manager=self, cf=self.cf,
                    ll_commander=self, _safe_sleep=self.sleep)
        self.select(340)
        for mock in (patch.object(kid, 'firmware_tag', return_value=kid.YIELD_TAG),
                     patch.object(kid, 'time', NS(time=lambda: self.now, monotonic=lambda: self.now))):
            mock.start()
            self.addCleanup(mock.stop)

    def select(self, mass):
        self.c.mission = mission(mass)
        self.c.missions = [self.c.mission]

    def add_update_callback(self, group, name, cb):
        self.callbacks[group+'.'+name] = cb

    def remove_update_callback(self, group, name, cb):
        self.assertIs(self.callbacks.pop(group+'.'+name), cb)

    def request_param_update(self, key):
        self.callbacks[key](key, str({**self.board, **self.values}[key]))

    def set_value(self, key, value):
        self.writes.append((key, value))
        self.values[key] = str(kid._fc_float(value)) if key == kid.YIELD_PARAM else value
        if key == kid.MODE and value == '2':
            self.enabled = self.now

    def get_value(self, key):
        return self.values[key]

    def sleep(self, seconds):
        self.now += seconds

    def send_position_setpoint(self, *args):
        self.setpoints.append(args)

    def get_latest_group_log_time(self, group):
        return self.now

    def get_latest_group_log_data(self, group):
        if group == 'POS_ACC':
            return dict(zip(('stateEstimate.'+a for a in 'xyz'), self.target()))
        if group == 'VEL_ORI':
            return {'stateEstimate.'+a: 0. for a in ('vx','vy','vz','roll','pitch')}
        if group == kid.DIAG_GROUP:
            return {'fcKid.followWhy': 3, 'fcKid.comV': .4, 'fcKid.clips': 0}
        if group == kid.MIX_GROUP:
            return {kid.MASS_PARAM: int(self.values[kid.MASS_PARAM])}
        dt = self.now - self.enabled if self.enabled is not None else -1.
        phase = 0 if dt < .3 else 1 if dt < .4 else 2 if dt < .81 else 3 if dt < .9 else 4
        return {'fcKid.phase': phase, 'fcKid.reason': 0, 'fcKid.active': phase in (2,3),
                'fcKid.yielded': self.delay_ms is not None and dt >= .4+self.delay_ms/1000,
                'fcKid.yieldMs': self.delay_ms or 0}

    def target(self):
        return tuple(self.c.mission['drones']['lb12']['target'])

    def test_missions_send_only_fixed_position_and_reset(self):
        for mass in (340, 85, 356):
            with self.subTest(mass=mass):
                self.select(mass)
                self.enabled = None
                self.writes.clear()
                self.setpoints.clear()
                kid.preflight(self.c)
                self.assertFalse(self.callbacks)
                with self.assertLogs(kid.LOG, 'INFO') as log:
                    kid.run_hold(self.c, self.target(), 15.)
                setting = self.c.mission['Interaction']['config']['fc_kid']['yield_threshold_n']
                self.assertEqual(self.writes, [(kid.MASS_PARAM,str(mass)),(kid.YIELD_PARAM,str(setting)),
                                               (kid.MODE,'2'),(kid.MODE,'0')])
                self.assertEqual(set(self.setpoints), {self.target()})
                self.assertEqual(sum('yielded at 88 ms' in s for s in log.output), 1)
                self.assertTrue(any('410 ms' in s for s in log.output))
                self.assertFalse(self.c._fc_kid_preflight_passed)

    def test_telemetry_size_and_units(self):
        blocks = kid.log_blocks(self.cf)
        sizes = {'uint8_t':1, 'uint16_t':2, 'int16_t':2, 'int32_t':4, 'uint32_t':4, 'float':4}
        for group, period in ((kid.GROUP,2),(kid.DIAG_GROUP,2),(kid.MIX_GROUP,50)):
            block = blocks[group]
            self.assertEqual(block['log_period_ms'], period)
            self.assertEqual(sum(sizes[v['type']] for k,v in block.items() if k.startswith('fcKid.')),26)
        self.assertEqual(blocks[kid.GROUP]['fcKid.yieldN']['unit'],'N')
        self.assertEqual(blocks[kid.GROUP]['fcKid.yieldMs']['unit'],'ms')
        self.assertIn('fcKid.clips', blocks[kid.DIAG_GROUP])
        self.assertNotIn('fcKid.predV', blocks[kid.GROUP])

    def test_invalid_or_missing_mass(self):
        settings = self.c.mission['Interaction']['config']['fc_kid']
        for value in (None, -1, 0, 65536, True, '85', 85.5):
            settings['target_mass_g'] = value
            with self.assertRaises(ValueError):
                kid.preflight(self.c)
        del settings['target_mass_g']
        with self.assertRaises(ValueError):
            kid.preflight(self.c)
        self.assertFalse(self.writes)

    def test_preset_firmware_rejects_other_masses_before_writing(self):
        self.board['fcKid.version'] = kid.PRESET_YIELD_VERSION
        self.select(356)
        with patch.object(kid, 'firmware_tag', return_value=kid.PRESET_YIELD_TAG):
            with self.assertRaisesRegex(ValueError, 'update the FC firmware'):
                kid.preflight(self.c)
            self.assertFalse(self.writes)
            self.select(340)
            kid.preflight(self.c)
        self.assertEqual(self.writes, [(kid.MASS_PARAM, '340'), (kid.YIELD_PARAM, '0.356')])

    def test_old_yaml_new_firmware(self):
        self.c.mission['Interaction']['config']['fc_kid'] = {'controller':'admittance'}
        with self.assertRaisesRegex(RuntimeError, 'controller mismatch'):
            kid.preflight(self.c)
        self.assertFalse(self.writes)

    def test_old_dynamic_threshold_images_cannot_arm(self):
        for tag in ('bolt-fcyld-26121408', 'bolt-fcyld-26121501'):
            with patch.object(kid, 'firmware_tag', return_value=tag):
                with self.assertRaisesRegex(RuntimeError, 'Unexpected LB12 firmware'):
                    kid.preflight(self.c)
        self.assertFalse(self.writes)
        self.assertFalse(self.c._fc_kid_preflight_passed)

    def test_wrong_image_or_partial_toc(self):
        with patch.object(kid,'firmware_tag',return_value=kid.ACTIVE_BRAKE_TAG), self.assertRaises(RuntimeError):
            kid.preflight(self.c)
        del self.toc['yieldMs']
        with self.assertRaises(RuntimeError):
            kid.preflight(self.c)
        self.assertFalse(self.writes)

    def test_changed_mass_and_mission_rejected(self):
        kid.preflight(self.c)
        self.values[kid.MASS_PARAM] = '85'
        with self.assertRaisesRegex(RuntimeError, 'mass changed'):
            kid.run_hold(self.c, self.target(), 15.)
        kid.preflight(self.c)
        self.select(85)
        with self.assertRaisesRegex(RuntimeError, 'mission changed'):
            kid.run_hold(self.c, self.target(), 15.)
        self.assertNotIn((kid.MODE,'2'),self.writes)

    def test_failed_readback_blocks_arm(self):
        with patch.object(kid, 'confirm_firmware_mode_parameters',
                          side_effect=[{'fcKid.version': kid.YIELD_VERSION}, RuntimeError('no fresh reply')]) as read:
            with self.assertRaisesRegex(RuntimeError, 'no fresh reply'):
                kid.preflight(self.c)
            setting = self.c.mission['Interaction']['config']['fc_kid']['yield_threshold_n']
            self.assertEqual(read.call_args.kwargs['expected'],
                             {kid.MODE:0,kid.MASS_PARAM:340,kid.YIELD_PARAM:kid._fc_float(setting)})
        self.assertFalse(self.c._fc_kid_preflight_passed)
        self.assertEqual(self.writes,[(kid.MASS_PARAM,'340'),(kid.YIELD_PARAM,str(setting))])

    def test_invalid_or_missing_threshold(self):
        settings = self.c.mission['Interaction']['config']['fc_kid']
        del settings['yield_threshold_n']
        with self.assertRaisesRegex(ValueError, 'yield_threshold_n'):
            kid.preflight(self.c)
        for value in (0, -1, True, '0.356*1', None, float('inf'), float('nan'), 1e-60, 1e60):
            settings['yield_threshold_n'] = value
            with self.assertRaisesRegex(ValueError, 'yield_threshold_n'):
                kid.preflight(self.c)
        self.assertFalse(self.writes)

    def test_threshold_is_independent_of_mass(self):
        settings = self.c.mission['Interaction']['config']['fc_kid']
        for threshold in (.25, .356, 1, 1.4):
            settings['yield_threshold_n'] = threshold
            kid.preflight(self.c)
            self.assertEqual(self.writes[-1], (kid.YIELD_PARAM, str(threshold)))
            self.assertEqual(self.c._fc_kid_yield_n, kid._fc_float(threshold))
        settings['yield_threshold_n'] = .45
        with self.assertRaisesRegex(RuntimeError, 'mission changed'):
            kid.run_hold(self.c, self.target(), 15.)
        self.assertNotIn((kid.MODE,'2'),self.writes)

    def test_threshold_readback_must_match_at_float32_precision(self):
        settings = self.c.mission['Interaction']['config']['fc_kid']
        settings['yield_threshold_n'] = .356
        with patch.object(kid, 'confirm_firmware_mode_parameters',
                          side_effect=[{'fcKid.version': kid.YIELD_VERSION},{kid.YIELD_PARAM:.3561}]):
            with self.assertRaisesRegex(RuntimeError, 'readback mismatch'):
                kid.preflight(self.c)
        self.assertFalse(self.c._fc_kid_preflight_passed)

    def test_immediate_yield_logs_zero_ms(self):
        self.delay_ms = 0
        kid.preflight(self.c)
        with self.assertLogs(kid.LOG, 'INFO') as log:
            kid.run_hold(self.c, self.target(), 15.)
        self.assertEqual(sum('yielded at 0 ms' in s for s in log.output), 1)

    def test_no_yield_until_handoff(self):
        self.delay_ms = None
        kid.preflight(self.c)
        with self.assertLogs(kid.LOG, 'INFO') as log:
            kid.run_hold(self.c, self.target(), 15.)
        self.assertEqual(sum('completed without reaching' in s for s in log.output), 1)
        self.assertFalse(any('yielded at' in s for s in log.output))
        self.assertEqual(self.writes[-1],(kid.MODE,'0'))

    def test_threshold_change_cleans_up(self):
        kid.preflight(self.c)
        def drift(seconds):
            self.sleep(seconds)
            if self.enabled is not None and self.now-self.enabled > .42:
                self.values[kid.YIELD_PARAM] = str(self.c._fc_kid_yield_n + .2)
        self.c._safe_sleep = drift
        with self.assertRaisesRegex(RuntimeError, 'threshold changed'):
            kid.run_hold(self.c, self.target(), 15.)
        self.assertEqual(self.writes[-1],(kid.MODE,'0'))

    def test_midrun_mass_change_cleans_up_mode(self):
        kid.preflight(self.c)
        def drift(seconds):
            self.sleep(seconds)
            if self.enabled is not None and self.now-self.enabled > .42:
                self.values[kid.MASS_PARAM] = '85'
        self.c._safe_sleep = drift
        with self.assertRaisesRegex(RuntimeError, 'mass changed'):
            kid.run_hold(self.c, self.target(), 15.)
        self.assertEqual(self.writes[-1],(kid.MODE,'0'))

    def test_download_routes_missions_to_fc_only(self):
        from controller import Controller
        for mass in (340, 85, 356):
            self.select(mass)
            owner = Controller.__new__(Controller)
            owner.args = self.c.args
            owner.args.intractable_illumination = owner.args.crazysim = False
            owner.uri = self.c.uri
            owner.manifest = {'mission': {'require_handshake': False}, 'controller': {
                'ip': '192.0.2.1', 'http_port': 8000, 'mission_file': f'fc_yield_{mass}g_lb12.yaml'}}
            content = io.BytesIO(yaml.safe_dump(self.c.mission).encode())
            with patch('controller.urllib.request.urlopen', return_value=content):
                owner.download_mission_config()
            self.assertTrue(owner._fc_kid_active)
            owner.use_flowdeck = False
            owner.init_coord, owner.mocap, owner.led = [.8, -1., .24], None, None
            owner.hl_commander, owner.ll_commander, owner._safe_sleep = Mock(), Mock(), Mock()
            owner._compute_viewpoint_transform = Mock(return_value=None)
            owner._compute_reference_offset = Mock(return_value=[0.,0.,0.])
            owner.viewpoint_offsets, owner.reference_offsets = [], []
            owner.animation_start_times, owner.animation_stop_times = [], []
            with patch('controller.InteractionsControl') as detector, patch.object(kid,'run_hold') as hold:
                owner.interation_switch()
            detector.assert_not_called()
            hold.assert_called_once_with(owner, self.target(), 15.)


if __name__ == '__main__':
    unittest.main()
