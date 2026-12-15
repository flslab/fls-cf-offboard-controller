import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np

from Interaction.position_handoff import (
    PositionHandoff, validate_position_handoff, handoff_enabled,
    add_handoff_logs, incoming_attitude_command,
)
from Interaction.tests.test_position_follow import parameters


class PositionHandoffTests(unittest.TestCase):
    def update(self, h, t, *, p=(0,0,1), v=(0,0,0), mp=(0,0,1), mv=(0,0,0),
               yaw=0., rp=(0.,0.), rates=(0,0,0), allow_hold=True, incoming=(0,0), motion_time=None):
        return h.update(position=p, velocity=v, attitude_rpy=[*rp,yaw], angular_velocity=rates,
            motion_position=mp, motion_velocity=mv, timestamp=t,
            motion_time=t if motion_time is None else motion_time, height=1.,
            incoming_rp_deg=incoming, allow_hold=allow_hold)

    def test_default_applies_to_all_coasts_but_not_direct_hold_or_other_behaviors(self):
        for mode in ('position','orientation','scurve'):
            c={'behavior':'level_coast','level_coast':{'coast_command_mode':mode}}
            self.assertTrue(handoff_enabled(c))
            self.assertIn('POSITION_HANDOFF',add_handoff_logs({}, {'Interaction':{'config':c}}))
            c['level_coast']['coasting_enabled']=False
            c['level_coast']['position_handoff']={'enabled':True}
            self.assertFalse(handoff_enabled(c))
            selected={'existing_group':{}}
            self.assertIs(add_handoff_logs(selected, {'Interaction':{'config':c}}), selected)
        self.assertFalse(handoff_enabled({'behavior':'translation_inertia'}))

    def test_master_switch_disables_capture_telemetry_for_every_coast(self):
        for mode in ('position', 'orientation', 'scurve'):
            with self.subTest(mode=mode):
                c = {'behavior': 'level_coast', 'level_coast': {
                    'coast_command_mode': mode, 'smooth_hover_transition': False,
                    'position_handoff': {'enabled': True}}}
                self.assertFalse(handoff_enabled(c))
                selected = {'existing_group': {}}
                self.assertIs(add_handoff_logs(selected, {'Interaction': {'config': c}}), selected)

    def test_actual_cascade_error_does_not_jump_with_estimator_bias_or_position_jump(self):
        for yaw in (0., .8, -1.7):
            h=PositionHandoff(parameters(), {}, {})
            self.update(h,0,yaw=yaw,mv=(0,.01,0))
            last_acc=None
            for k in range(1,65):
                p=np.array([.003 if k>=20 else 0.,0.,1.])
                v=np.array([-.04,.055,0.]) if k>=20 else np.array([0.,.01,0.])
                cmd,log=self.update(h,k*.01,p=p,v=v,yaw=yaw,mv=(0,.01,0))
                c,s=math.cos(yaw),math.sin(yaw);r=np.array([[c,s],[-s,c]])
                error=h.kp*(r@(cmd[:2]-p[:2]))-r@v[:2]
                implied_acc=r.T@(9.81*np.radians(h.kv)*error)
                np.testing.assert_allclose(implied_acc,log['position_handoff_acceleration_m_s2'],atol=1e-12)
                if last_acc is not None:
                    self.assertLessEqual(np.linalg.norm(implied_acc-last_acc),.020000001)
                last_acc=implied_acc
            self.assertTrue(h.complete)
            np.testing.assert_allclose(h.anchor,[0,0,1])

    def test_capture_preserves_outgoing_command_and_bounds_combined_acceleration(self):
        h=PositionHandoff(parameters(), {}, {})
        cmd,log=self.update(h,0,mv=(.25,-.2,0),v=(.25,-.2,0),incoming=(1.,-2.))
        np.testing.assert_allclose(log['position_handoff_nominal_pitch_roll_deg'],[-2.,1.],atol=1e-12)
        old=np.array(log['position_handoff_acceleration_m_s2'])
        for k in range(1,100):
            _,log=self.update(h,k*.01,mv=(.25,-.2,0),v=(.25,-.2,0),allow_hold=False)
            a=np.array(log['position_handoff_acceleration_m_s2'])
            self.assertLessEqual(np.linalg.norm(a),.800000001)
            self.assertLessEqual(np.linalg.norm(a-old),.020000001)
            old=a
        self.assertFalse(h.complete)
        self.assertLess(np.dot(old,[.25,-.2]),0)

    def test_lb12_fallback_captures_with_bounded_seed_after_high_outgoing_tilt(self):
        h = PositionHandoff(parameters(), {'max_offset_enabled': False}, {})
        incoming = np.array([4.204033851623535, 23.29046058654785])
        cmd, log = self.update(h, 0., incoming=incoming)
        incoming_accel = 9.81 * math.radians(math.hypot(*incoming))
        self.assertTrue(np.isfinite(cmd).all())
        self.assertAlmostEqual(log['position_handoff_incoming_acceleration_m_s2'], incoming_accel)
        np.testing.assert_allclose(
            log['position_handoff_nominal_pitch_roll_deg'], incoming[::-1] * (.8 / incoming_accel))
        for k in range(1, 101):
            _, log = self.update(h, k * .01)
            self.assertLessEqual(np.linalg.norm(log['position_handoff_acceleration_m_s2']), .800000001)
        self.assertTrue(h.complete)

    def test_hold_anchor_is_physical_not_frozen_bias_offset_and_remains_corrected(self):
        h=PositionHandoff(parameters(), {}, {})
        for k in range(60):
            cmd,log=self.update(h,k*.01,p=(.01,.02,1),mp=(.01,.02,1),v=(0,.055,0))
        self.assertTrue(h.complete)
        np.testing.assert_allclose(h.anchor,[.01,.02,1])
        self.assertAlmostEqual(cmd[1],.02+.055/2.1)
        for k in range(60,85):
            cmd,log=self.update(h,k*.01,p=(.01,.02,1),mp=(.01,.02,1),v=(0,0,0))
        np.testing.assert_allclose(cmd,h.anchor,atol=1e-12)
        # A physical displacement after capture is corrected toward this anchor.
        for k in range(85,110):
            cmd,log=self.update(h,k*.01,p=(.01,.04,1),mp=(.01,.04,1),v=(0,.055,0))
        self.assertLess(log['position_handoff_acceleration_m_s2'][1],0)
        np.testing.assert_allclose(h.anchor,[.01,.02,1])

    def test_speed_tilt_rate_acceleration_and_ack_each_prevent_early_hold(self):
        for overrides in ({'mv':(.03,0,0)}, {'rp':(.02,0)}, {'rates':(.2,0,0)}, {'allow_hold':False}):
            with self.subTest(overrides=overrides):
                h=PositionHandoff(parameters(), {}, {})
                for k in range(90):self.update(h,k*.01,**overrides)
                self.assertFalse(h.complete)
        h=PositionHandoff(parameters(), {}, {'settle_acceleration_m_s2':.05})
        for k in range(70):
            self.update(h,k*.01,mv=((.019 if k%2 else -.019),0,0))
        self.assertFalse(h.complete)

    def test_handoff_holds_cross_position_and_settles_with_matching_hover_tilt(self):
        handoff = PositionHandoff(parameters(), {}, {})
        push = np.array([.6, .8])
        cross = np.array([-.8, .6])
        entry_xy = np.array([-.10, .20])
        forward_displacement = .06
        observed_xy = entry_xy + forward_displacement*push + .012*cross
        nominal_rp_deg = np.zeros(2)

        for k in range(65):
            pos = np.array([*(entry_xy if k == 0 else observed_xy), 1.])
            _, status = handoff.update(
                position=pos, velocity=np.zeros(3),
                attitude_rpy=[*np.radians(nominal_rp_deg), .7], angular_velocity=np.zeros(3),
                motion_position=pos, motion_velocity=np.zeros(3),
                timestamp=k*.01, motion_time=k*.01, height=1., incoming_rp_deg=(0., 0.),
                allow_hold=False, settle_before_hold=True, push_direction_xy=push,
            )
            nominal_rp_deg = np.array(status['position_handoff_nominal_pitch_roll_deg'][::-1])
            acceleration = np.array(status['position_handoff_acceleration_m_s2'])
            if handoff.anchor is None:
                self.assertAlmostEqual(float(np.dot(acceleration, push)), 0., places=10)

        self.assertLess(float(np.dot(acceleration, cross)), 0.)
        self.assertGreater(np.linalg.norm(nominal_rp_deg), .5)
        self.assertAlmostEqual(status['position_handoff_cross_error_m'], -.012)
        self.assertFalse(handoff.complete)  # Estimator 2 must still be confirmed.
        np.testing.assert_allclose(handoff.anchor, [*(entry_xy + forward_displacement*push), 1.])

    def test_reverse_handoff_locks_furthest_forward_position_and_waits_for_fresh_ack_state(self):
        for x, vx in ((.009, -.02), (.004, -.002)):
            with self.subTest(position=x, speed=vx):
                h = PositionHandoff(parameters(), {}, {}, scurve_brake_release=True)

                def update(t, x, vx, *, motion_time=None, allow_hold=False):
                    return h.update(
                        position=(x, 0., 1.), velocity=(.04, 0., 0.), attitude_rpy=(.04, 0., 0.),
                        angular_velocity=(0., 0., 0.), motion_position=(x, .2 if t == 0. else .201, 1.),
                        motion_velocity=(vx, -.12, 0.), timestamp=t,
                        motion_time=t if motion_time is None else motion_time,
                        height=1., incoming_rp_deg=(0., 0.), allow_hold=allow_hold,
                        settle_before_hold=True, push_direction_xy=(1., 0.),
                    )

                update(0., 0., .05)
                update(.02, .01, .04)
                update(.04, .009, -.004)
                update(.05, x, vx, motion_time=.04)
                self.assertFalse(h.reverse_handoff)
                self.assertIsNone(h.anchor)

                _, status = update(.06, x, vx)
                self.assertTrue(status['position_handoff_reverse_handoff'])
                self.assertFalse(h.complete)
                np.testing.assert_allclose(h.anchor, [.01, .2, 1.])
                update(.07, x, vx, motion_time=.06, allow_hold=True)
                self.assertFalse(h.complete)
                update(.08, x, vx, allow_hold=True)
                self.assertTrue(h.complete)
                h.reset()
                self.assertFalse(h.reverse_handoff)

    def test_reverse_after_the_normal_anchor_latches_still_bypasses_settling(self):
        h = PositionHandoff(parameters(), {}, {}, scurve_brake_release=True)
        for k in range(55):
            h.update(
                position=(0., 0., 1.), velocity=(0., 0., 0.), attitude_rpy=(0., 0., 0.),
                angular_velocity=(0., 0., 0.), motion_position=(0., 0., 1.),
                motion_velocity=(0., 0., 0.), timestamp=k*.01, motion_time=k*.01,
                height=1., incoming_rp_deg=(0., 0.), allow_hold=False,
                settle_before_hold=True, push_direction_xy=(1., 0.),
            )
        self.assertIsNotNone(h.anchor)
        self.assertFalse(h.complete)
        self.update(h, .55, mp=(-.001, 0., 1.), mv=(-.03, 0., 0.), allow_hold=False)
        self.assertTrue(h.reverse_handoff)
        self.assertFalse(h.complete)
        self.update(h, .56, mp=(-.002, 0., 1.), mv=(-.03, 0., 0.), allow_hold=True)
        self.assertTrue(h.complete)

    def test_scurve_unwinds_inherited_braking_with_a_longitudinal_jerk_budget(self):
        push = np.array([.6, .8])
        cross = np.array([-.8, .6])
        yaw = .7
        rotation = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        initial = -.65*push + .2*cross
        incoming = np.degrees(-(rotation @ initial)[::-1]/9.81)
        position = np.array([0., 0., 1.])
        velocity = np.array([*(.05*push + .02*cross), 0.])
        dt = .01

        for inherited, command in ((initial, incoming), (-initial, -incoming)):
            with self.subTest(inherited=inherited):
                ordinary = PositionHandoff(parameters(), {}, {})
                released = PositionHandoff(parameters(), {}, {}, scurve_brake_release=True)
                previous = inherited
                accelerated_release = False
                for i in range(40):
                    state = dict(
                        position=position, velocity=velocity, attitude_rpy=(0., 0., yaw),
                        angular_velocity=np.zeros(3), motion_position=position,
                        motion_velocity=velocity, timestamp=i*dt, motion_time=i*dt,
                        height=1., incoming_rp_deg=command, allow_hold=False, push_direction_xy=push,
                    )
                    _, baseline = ordinary.update(**state)
                    _, faster = released.update(**state)
                    acceleration = np.array(faster['position_handoff_acceleration_m_s2'])
                    step = acceleration-previous
                    limit = .04 if i*dt < .25 else .02
                    self.assertLessEqual(np.linalg.norm(step), limit + 1e-12)
                    self.assertLessEqual(abs(step @ cross), .02 + 1e-12)
                    self.assertLessEqual(np.linalg.norm(acceleration), .8 + 1e-12)
                    if i == 0:
                        np.testing.assert_allclose(faster['position_handoff_nominal_pitch_roll_deg'],
                                                   command[::-1], atol=1e-12)
                    if np.linalg.norm(step) > .02 + 1e-12:
                        accelerated_release = True
                        self.assertGreater(step @ push, 0.)
                        self.assertLessEqual(acceleration @ push, 0.)
                    if inherited @ push > 0.:
                        np.testing.assert_allclose(acceleration, baseline['position_handoff_acceleration_m_s2'])
                    previous = acceleration
                self.assertEqual(accelerated_release, bool(inherited @ push < 0.))

    def test_duplicate_vicon_does_not_satisfy_dwell_and_bad_samples_abort(self):
        h=PositionHandoff(parameters(), {}, {})
        for k in range(30):self.update(h,k*.01)
        for k in range(30,33):self.update(h,k*.01,motion_time=.29)
        self.assertFalse(h.complete)
        with self.assertRaisesRegex(ValueError,'stale'):self.update(h,.34,motion_time=.29)
        with self.assertRaisesRegex(ValueError,'fresh'):self.update(h,.32)
        h=PositionHandoff(parameters(), {}, {})
        self.update(h,0)
        with self.assertRaisesRegex(ValueError,'fresh'):self.update(h,.2)
        with self.assertRaises(ValueError):self.update(PositionHandoff(parameters(),{},{}),0,v=(np.nan,0,0))

    def test_capture_continues_past_old_timeout_and_can_settle_later(self):
        for options in ({}, {'timeout_s':.2}):
            with self.subTest(options=options):
                h=PositionHandoff(parameters(), {}, options)
                for k in range(501):
                    command, status=self.update(h,k*.01,mv=(.2,0,0))
                self.assertFalse(h.complete)
                self.assertIsNone(h.anchor)
                self.assertTrue(np.isfinite(command).all())
                self.assertEqual(status['position_handoff_elapsed_s'],5.)
                for k in range(501,701):
                    self.update(h,k*.01)
                self.assertTrue(h.complete)

    def test_infeasible_commands_do_not_silently_freeze(self):
        with self.assertRaisesRegex(ValueError,'outgoing roll/pitch'):
            self.update(PositionHandoff(parameters(),{},{}),0,incoming=(math.nan,0))
        with self.assertRaisesRegex(ValueError,'velocity limits'):
            self.update(PositionHandoff(parameters(),{},{}),0,v=(3,0,0))
        with self.assertRaisesRegex(ValueError,'offset'):
            self.update(PositionHandoff(parameters(),{},{}),0,v=(1.5,0,0))

    def test_disabled_offset_limit_applies_to_capture_but_keeps_other_envelopes(self):
        h = PositionHandoff(parameters(), {'max_offset_enabled': False}, {})
        cmd, log = self.update(h, 0., v=(1.5, 0., 0.))
        self.assertGreater(np.linalg.norm(cmd[:2]), .6)
        self.assertAlmostEqual(h.kp[0] * cmd[0], 1.5)
        np.testing.assert_allclose(log['position_handoff_acceleration_m_s2'], [0., 0.])
        with self.assertRaisesRegex(ValueError, 'velocity limits'):
            self.update(PositionHandoff(parameters(), {'max_offset_enabled': False}, {}),
                        0., v=(3., 0., 0.))
        with self.assertRaisesRegex(ValueError, 'envelope'):
            h.check_incoming_command((20., 0.))

    def test_slower_vicon_stream_advances_dwell_only_on_new_samples(self):
        h=PositionHandoff(parameters(), {}, {})
        for k in range(60):
            self.update(h,k*.01,motion_time=(k//2)*.02)
        self.assertTrue(h.complete)

    def test_config_and_stale_command_rejected(self):
        for opts in ({'enabled':1},{'transition_s':0},{'max_vicon_skew_s':.1},{'unknown':1}):
            with self.assertRaises(ValueError):validate_position_handoff(opts)
        lm=SimpleNamespace(get_nearest_group_log_data=Mock(return_value=({'controller.roll':1.,'controller.pitch':2.,'time':1.},0.)),
            get_latest_group_log_time=Mock(return_value=1.))
        np.testing.assert_equal(incoming_attitude_command(lm,1.,1.01,.05),[1.,2.])
        with self.assertRaisesRegex(RuntimeError,'fresh'):incoming_attitude_command(lm,1.,1.2,.05)

    def test_command_pairs_on_device_clock_and_checks_selected_packet_age(self):
        packet={'controller.roll':1.,'controller.pitch':2.,'time':1.0}
        lm=SimpleNamespace(
            get_nearest_group_log_data=Mock(side_effect=AssertionError('host pairing')),
            get_nearest_group_log_data_by_cf_timestamp=Mock(return_value=(packet,.01)),
            get_latest_group_log_time=Mock(return_value=1.10))
        np.testing.assert_equal(incoming_attitude_command(lm,.96,1.02,.05,
            state_cf_timestamp_ms=1234),[1.,2.])
        lm.get_nearest_group_log_data_by_cf_timestamp.assert_called_with('POSITION_HANDOFF',1234)
        # A fresh latest callback cannot rescue the selected stale packet.
        with self.assertRaisesRegex(RuntimeError,'command_age_s='):
            incoming_attitude_command(lm,1.1,1.1,.05,state_cf_timestamp_ms=1234)
        lm.get_nearest_group_log_data_by_cf_timestamp.return_value=(dict(packet,time=1.1),.06)
        with self.assertRaisesRegex(RuntimeError,'state_skew_s=0.06'):
            incoming_attitude_command(lm,1.1,1.1,.05,state_cf_timestamp_ms=1234)
        lm.get_latest_group_log_time.assert_not_called()

    def test_delayed_plant_with_bias_switch_stops_without_centimeter_reverse(self):
        # Independent simple lagged planar plant, not flight validation.
        h=PositionHandoff(parameters(), {}, {})
        p=np.array([0.,0.,1.]);v=np.array([.02,0.,0.]);acc=np.zeros(2);queue=[];positions=[]
        dt=.01
        for k in range(250):
            bias=np.array([.055,0.,0.]) if k>=10 else np.zeros(3)
            target,log=self.update(h,k*dt,p=p,v=v+bias,mp=p,mv=v)
            error=h.kp*(target[:2]-p[:2])-(v+bias)[:2]
            queue.append(9.81*np.radians(h.kv)*error)
            desired=queue[max(0,k-2)]
            acc+=(desired-acc)*dt/.08
            v[:2]+=acc*dt;p[:2]+=v[:2]*dt;positions.append(p[0])
        self.assertTrue(h.complete)
        self.assertLess(np.linalg.norm(v[:2]),.005)
        self.assertLess(max(np.maximum.accumulate(positions)-positions),.002)

    def test_scurve_capture_resists_sustained_reverse_drift_while_waiting_for_ack(self):
        handoff = PositionHandoff(parameters(), {}, {}, scurve_brake_release=True)
        push = np.array([.6, .8])
        yaw = .7
        rotation = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        position = np.array([.55, .48, 1.])
        entry_xy = position[:2].copy()
        velocity = np.array([*(.008*push), 0.])
        actual_acceleration = np.zeros(2)
        commands = []
        along_positions = []
        dt = .01
        for k in range(600):
            roll_pitch = -(rotation @ actual_acceleration)[::-1]/9.81
            target, status = handoff.update(
                position=position, velocity=velocity, attitude_rpy=[*roll_pitch, yaw],
                angular_velocity=(.10, 0., 0.), motion_position=position, motion_velocity=velocity,
                timestamp=k*dt, motion_time=k*dt, height=1., incoming_rp_deg=(0., 0.),
                allow_hold=False, settle_before_hold=True, push_direction_xy=push,
            )
            velocity_error = handoff.kp*(rotation @ (target[:2]-position[:2])) - rotation @ velocity[:2]
            commands.append(rotation.T @ (9.81*np.radians(handoff.kv)*velocity_error))
            requested = commands[max(0, k-2)]
            actual_acceleration += (requested - .18*push - actual_acceleration)*dt/.08
            velocity[:2] += actual_acceleration*dt
            position[:2] += velocity[:2]*dt
            along_positions.append(float(push @ (position[:2]-entry_xy)))

        self.assertTrue(handoff.reverse_handoff)
        self.assertGreaterEqual(float(push @ (handoff.anchor[:2]-entry_xy)), 0.)
        self.assertFalse(handoff.complete)
        self.assertGreater(status['position_handoff_backtrack_m'], .005)
        self.assertLess(max(np.maximum.accumulate(along_positions)-along_positions), .03)


if __name__=='__main__':unittest.main()
