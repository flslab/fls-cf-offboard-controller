import numpy as np

from Interaction.offline_braking_selector import FrozenTiltModel
from Interaction.simulate_push_contact_feedback import (
    Case, COMPLIANT, CONTROL_PERIOD, DT, Gains, HandForcePreview, HandPreview, PAD_HALF_HEIGHT, pad_wrench, simulate,
    virtual_contact_reference,
)


FIT = FrozenTiltModel(.014, 12., .45, .92, 1.)


def test_sensor_reports_reaction_at_pad_and_moment_transforms_to_vehicle_com():
    zero = np.zeros(2)
    heights = np.array([.04, -.04])
    sensor_force, sensor_moment, com_moment = pad_wrench(
        zero, zero, zero, zero, heights, .002, 0., 170., .9)

    np.testing.assert_allclose(sensor_force, [-.34, -.34])
    np.testing.assert_allclose(sensor_moment, 0., atol=1e-12)
    np.testing.assert_allclose(com_moment, [.0136, -.0136])

    sensor_force, sensor_moment, com_moment = pad_wrench(
        zero, zero, np.full(2, .1), zero, zero, 0., 0., 170., .9)
    assert np.all(sensor_force < 0.)
    assert np.all(sensor_moment > 0.)
    np.testing.assert_allclose(com_moment, -sensor_moment)
    assert np.all(np.abs(sensor_moment) <= PAD_HALF_HEIGHT * -sensor_force)


def test_loop_uses_delayed_load_cell_samples_and_disengages_after_withdrawal():
    gains = Gains(proportional=.4, moment=1., assist_max_n=.45, target_feedforward=1.,
                  inner_wn=30., pad_tracking_wn=3.)
    cases = [Case('medium', .02, 0), Case('medium', .02, 301, touch=False)]
    data = simulate(cases, FIT, gains, fixture=COMPLIANT)
    time = data['time_s']
    source = np.arange(0, len(time), round(.010 / DT))
    delayed = np.maximum(0, source - round(.014 / DT))
    np.testing.assert_allclose(data['sample_force_n'][source, 0], data['hand_force_n'][delayed, 0])
    np.testing.assert_allclose(data['sample_moment_nm'][source, 0], data['hand_moment_nm'][delayed, 0])

    active = data['contact_active'][:, 0].astype(bool)
    assert active.any()
    assert not active[time >= data['release_s'][0] + .040].any()
    assert not data['contact_active'][:, 1].any()
    assert not data['opposition_n'][:, 1].any()
    assert not data['counter_moment_nm'][:, 1].any()


def test_virtual_reference_balances_static_and_sliding_friction_and_never_pulls():
    hand_x = np.array([0., .001, .002, .003, .004, .005, -.001])[:, None]
    hand_v = np.zeros_like(hand_x)
    inside = np.array([True] * 6 + [False])[:, None]
    forces = virtual_contact_reference(hand_x, hand_v, inside, 170., .9)
    force = forces['reference_n'][:, 0]
    inertia = forces['virtual_inertia_n'][:, 0]
    friction = forces['virtual_friction_n'][:, 0]
    drag = forces['virtual_air_drag_n'][:, 0]

    np.testing.assert_allclose(force, inertia + friction + drag, atol=1e-12)
    np.testing.assert_allclose(friction[1:3], [.17, .26])
    assert inertia[1] == 0.
    assert inertia[2] > 0.
    assert drag[3] > 0.
    assert force[-1] == 0.
    assert np.all(force >= 0.)


def test_virtual_reference_is_independent_of_drone_control_and_push_height():
    cases = [Case('variable', -.04, 300), Case('variable', .04, 300)]
    baseline = simulate(cases, FIT, fixture=COMPLIANT)
    controlled = simulate(cases, FIT, Gains(target_feedforward=1., moment=1.), fixture=COMPLIANT)
    np.testing.assert_array_equal(baseline['reference_n'], controlled['reference_n'])
    np.testing.assert_array_equal(baseline['reference_n'][:, 0], baseline['reference_n'][:, 1])


def test_hand_preview_is_causal_and_does_not_depend_on_other_trials():
    settings = HandPreview(.10, .7, .13, recovery_s=.08)
    together = HandForcePreview(settings, COMPLIANT, 2)
    alone = HandForcePreview(settings, COMPLIANT, 1)
    added = []
    for tick in range(34):
        time = tick * CONTROL_PERIOD
        after_change = max(0., time - .12)
        position = np.array([.5 * time**2, .5 * time**2 + .2 * after_change**2])
        speed = np.array([time, time + .4 * after_change])
        acceleration = np.array([1., 1. + .4 * (after_change > 0.)])
        contact = np.array([.04 <= time < .32, .04 <= time < .29])
        both = together.update(time, position, speed, acceleration, contact)
        single = alone.update(time, position[:1], speed[:1], acceleration[:1], contact[:1])
        for batched, individual in zip(both, single):
            np.testing.assert_array_equal(batched[:1], individual)
            if time <= .12:
                assert batched[0] == batched[1]
        added.append(both[0][0])
    assert max(added) > 0.
    assert not np.any(added[:4])
    assert not np.any(added[26:])


def test_preview_uses_same_reference_and_requires_detected_contact():
    gains = Gains(target_feedforward=.9, inner_wn=30., pad_tracking_wn=2.)
    cases = [Case('variable', .02, 0), Case('variable', .02, 501, touch=False)]
    baseline = simulate(cases, FIT, gains, fixture=COMPLIANT)
    preview = simulate(cases, FIT, gains, fixture=COMPLIANT, hand_preview=HandPreview(.10, .7, .15))
    np.testing.assert_array_equal(baseline['reference_n'], preview['reference_n'])
    assert np.max(preview['preview_opposition_n'][:, 0]) > 0.
    assert not np.any(preview['preview_opposition_n'][:, 1])
    assert not np.any(preview['preview_opposition_n'][preview['contact_active'] == 0.])


def test_actuator_feedforward_uses_contact_gate_and_a_zero_correction_replays_the_blue_controller():
    class FixedCorrection:
        def __init__(self, count, force_n):
            self.correction = np.full(count, force_n)

        def update(self, sample):
            assert self.correction.shape == sample.force.shape
            return self.correction

    gains = Gains(target_feedforward=.9, inner_wn=30., pad_tracking_wn=2.)
    cases = [Case('variable', .02, 0), Case('variable', .02, 501, touch=False)]
    baseline = simulate(cases, FIT, gains, fixture=COMPLIANT)
    zero = simulate(cases, FIT, gains, fixture=COMPLIANT,
                    feedforward_factory=lambda _, count: FixedCorrection(count, 0.))
    boost = simulate(cases, FIT, gains, fixture=COMPLIANT,
                     feedforward_factory=lambda _, count: FixedCorrection(count, .4))
    for field in ('reference_n', 'hand_force_n', 'actual_opposition_n', 'contact_active'):
        np.testing.assert_array_equal(baseline[field], zero[field])
    assert np.any(boost['actuator_feedforward_n'][:, 0])
    assert not np.any(boost['actuator_feedforward_n'][boost['contact_active'] == 0.])
    assert not np.any(boost['opposition_n'][:, 1])


def test_faster_slew_is_optional_and_applies_only_during_the_gated_onset():
    class OnsetBoost:
        slew_active = np.array([False, True])

        def update(self, sample):
            return np.full_like(sample.force, .58)

    gains = Gains(target_feedforward=.9, inner_wn=30., pad_tracking_wn=2.)
    cases = [Case('variable', .02, 0)] * 2
    normal = simulate(cases, FIT, gains, fixture=COMPLIANT, feedforward_factory=lambda *_: OnsetBoost())
    fast = simulate(cases, FIT, gains, fixture=COMPLIANT, feedforward_factory=lambda *_: OnsetBoost(),
                    feedforward_slew_deg_s=360.)
    np.testing.assert_array_equal(normal['hand_force_n'][:, 0], fast['hand_force_n'][:, 0])
    onset = int(np.flatnonzero(fast['contact_active'][:, 1])[0])
    np.testing.assert_array_equal(normal['command_tilt_deg'][:onset, 1], fast['command_tilt_deg'][:onset, 1])
    changes = np.abs(np.diff(fast['command_tilt_deg'][:, 1]))
    assert np.max(changes) > 1.8 and np.max(changes) <= 3.6 + 1e-10
    rest = fast['time_s'][1:] >= fast['time_s'][onset] + .14 - 1e-12
    assert np.max(changes[rest]) <= 1.8 + 1e-10


def test_height_blind_controller_cannot_read_height_or_moment_but_plant_still_uses_height():
    class ForceOnlyCorrection:
        def update(self, sample):
            for field in ('push_height', 'hand_moment', 'hand_pos', 'hand_speed', 'hand_acceleration'):
                assert not np.any(getattr(sample, field))
            return np.zeros_like(sample.force)

    cases = [Case('variable', -.04, 0), Case('variable', .04, 0)]
    gains = Gains(target_feedforward=.35, proportional=.35, moment=.5, inner_wn=30.)
    data = simulate(cases, FIT, gains, fixture=COMPLIANT, use_contact_height=False,
                    feedforward_factory=lambda *_: ForceOnlyCorrection())
    assert np.any(data['contact_active'])
    assert not np.any(data['counter_moment_nm'])
    assert not np.array_equal(data['body_moment_nm'][:, 0], data['body_moment_nm'][:, 1])
    np.testing.assert_array_equal(data['reference_n'][:, 0], data['reference_n'][:, 1])
