"""Low-contact onset and recapture pulse added to the frozen green rollout."""
from __future__ import annotations

from dataclasses import dataclass
from itertools import product

import numpy as np

from Interaction.push_contact_guarded_rollout import GuardedRollout, GuardedRolloutSettings
from Interaction.push_contact_actuator_feedforward import ContactActuatorRollout, RolloutSettings
from Interaction.push_contact_onset_feedforward import OnsetPulseFeedforward, OnsetPulseSettings
from Interaction.push_contact_pulse_feedforward import InversePulseSettings
from Interaction.push_contact_recovery_feedforward import RecoveryPulseSettings
from Interaction.simulate_push_contact_feedback import OPPOSITION_MAX


GREEN_SETTINGS = GuardedRolloutSettings(-.035, .75, .16, .14, .10)


@dataclass(frozen=True)
class LowHeightSettings:
    floor_n: float
    boost_s: float
    recapture_n: float
    recapture_start_s: float
    recapture_end_s: float = .17
    upper_height_m: float = -.028
    motion_guard_m_s: float = 0.

    def __call__(self, fixture, count):
        return LowHeightPulse(self, fixture, count)


class LowHeightPulse:
    """Use measured lever arm and motion to limit changes to low push points."""

    def __init__(self, settings, fixture, count):
        self.settings = settings
        self.green = GuardedRollout(GREEN_SETTINGS, fixture, count)
        self.onset = np.full(count, np.inf)
        self.motion = np.zeros(count)

    def update(self, sample):
        settings = self.settings
        green = self.green.update(sample)
        self.onset = np.where(sample.contact, np.minimum(self.onset, sample.time_s), self.onset)
        age = sample.time_s - self.onset
        # The limited switch changes neither the green arm's contact gate nor
        # the simulated inner loop's 180 deg/s slew ceiling.
        weight = np.where(sample.contact, np.clip((settings.upper_height_m - sample.push_height) / .008,
                                                  0., 1.), 0.)
        pulse = np.clip((settings.boost_s - age) / .02, 0., 1.)
        target = np.clip(settings.floor_n, 0., OPPOSITION_MAX)
        correction = pulse * np.maximum(0., target - sample.base_opposition - green)
        rise = np.clip((age - settings.recapture_start_s) / .02, 0., 1.)
        fall = np.clip((settings.recapture_end_s - age) / .025, 0., 1.)
        correction -= settings.recapture_n * rise * fall
        if settings.motion_guard_m_s:
            motion = np.maximum(0., sample.hand_speed) + .07 * np.maximum(0., sample.hand_acceleration)
            self.motion += .40 * (motion - self.motion)
            weight *= np.clip(1. - (self.motion - settings.motion_guard_m_s) / .07, 0., 1.)
        return green + weight * correction


@dataclass(frozen=True)
class LowHeightSwitchSettings:
    mode: str
    blend: float = 1.
    guard_m_s: float = 0.
    window_s: float = .13
    upper_height_m: float = -.028

    def __call__(self, fixture, count):
        return LowHeightSwitch(self, fixture, count)


class LowHeightSwitch:
    """Pair the unchanged green arm with an earlier, short-horizon low arm."""

    def __init__(self, settings, fixture, count):
        self.cfg = settings
        self.green = GuardedRollout(GREEN_SETTINGS, fixture, count)
        if settings.mode == 'onset':
            self.low = OnsetPulseFeedforward(OnsetPulseSettings(.23, .06, 0., .07, 0., minimum_floor_n=.18),
                                             fixture, count)
        elif settings.mode == 'recovery':
            pulse = RecoveryPulseSettings(.26, .06, 0., .20, 2., recovery_limit_n=.10, pitch_gain_n_rad=0.,
                                          motion_guard_m_s=.13)
            self.low = pulse(fixture, count)
        elif settings.mode == 'inverse':
            pulse = InversePulseSettings(.06, .06, 1.1, max_extra_n=.23, recovery_gain=0.)
            self.low = pulse(fixture, count)
        elif settings.mode == 'rollout':
            rollout = RolloutSettings(.14, settings.window_s, .05, .16, terminal_cost=.10,
                                      motion_guard_m_s=settings.guard_m_s)
            self.low = ContactActuatorRollout(rollout, fixture, count)
        else:
            raise ValueError(f'Unknown low-contact controller {settings.mode!r}')

    def update(self, sample):
        green = self.green.update(sample)
        low = self.low.update(sample)
        fraction = np.clip((self.cfg.upper_height_m - sample.push_height) / .008, 0., 1.)
        return green + self.cfg.blend * fraction * (low - green)


def tuning_candidates():
    for floor, boost, (recovery, start, end), guard in product(
        (.28, .42, OPPOSITION_MAX), (.065, .095, .115),
        ((0., .10, .17), (.12, .09, .175), (.24, .095, .205), (.24, .125, .225)), (0., .14)
    ):
        settings = LowHeightSettings(floor, boost, recovery, start, end, motion_guard_m_s=guard)
        yield settings, settings
    for mode, blend in product(('onset', 'recovery', 'inverse'), (.45, .75, 1.)):
        settings = LowHeightSwitchSettings(mode, blend)
        yield settings, settings
    for blend, guard, window in product((.35, .60, .85), (.07, .11, .15), (.10, .13, .16)):
        settings = LowHeightSwitchSettings('rollout', blend, guard, window)
        yield settings, settings
    for blend, guard, window in product((.08, .12, .18, .24, .30), (.045, .075, .105), (.08, .105, .13)):
        settings = LowHeightSwitchSettings('rollout', blend, guard, window)
        yield settings, settings


def shortlisted_candidates():
    """Freeze conservative blends for the separate parent validation."""
    for blend, guard, window in ((.18, .075, .13), (.24, .075, .105), (.08, .105, .13)):
        settings = LowHeightSwitchSettings('rollout', blend, guard, window)
        yield settings, settings
