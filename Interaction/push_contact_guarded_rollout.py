"""Blend the frozen inverse pulse with a more aggressive contact rollout by lever arm."""
from __future__ import annotations

from dataclasses import dataclass
from functools import partial
from itertools import product

import numpy as np

from Interaction.push_contact_actuator_feedforward import ContactActuatorRollout, RolloutSettings
from Interaction.push_contact_fast_onset import FastOnsetFeedforward, FastOnsetSettings
from Interaction.push_contact_pulse_feedforward import InversePulseSettings


@dataclass(frozen=True)
class GuardedRolloutSettings:
    min_height_m: float
    blend: float
    window_s: float
    horizon_s: float = .14
    terminal_cost: float = .10


class GuardedRollout:
    """Keep the prior controller at push points where pitch can unload the pad."""

    def __init__(self, settings, fixture, count):
        self.settings = settings
        incumbent = InversePulseSettings(.12, .14, .3, max_extra_n=.33, recovery_gain=0.)
        self.incumbent = incumbent(fixture, count)
        rollout = RolloutSettings(settings.horizon_s, settings.window_s, .05, .16,
                                  terminal_cost=settings.terminal_cost)
        self.rollout = ContactActuatorRollout(rollout, fixture, count)

    def update(self, sample):
        fallback = self.incumbent.update(sample)
        correction = self.rollout.update(sample)
        fraction = np.clip((sample.push_height - self.settings.min_height_m) / .015, 0., 1.)
        return fallback + self.settings.blend * fraction * (correction - fallback)


class FastWithInverseFallback:
    """Use faster onset only at higher push points; replay the inverse elsewhere."""

    def __init__(self, settings, fixture, count):
        self.fast = FastOnsetFeedforward(settings, fixture, count)
        self.slew_active = self.fast.slew_active
        self.inverse = InversePulseSettings(.12, .14, .3, max_extra_n=.33, recovery_gain=0.)(fixture, count)

    def update(self, sample):
        candidate = self.fast.update(sample)
        fallback = self.inverse.update(sample)
        return np.where(self.slew_active, candidate, fallback)


def tuning_candidates():
    for height, fraction, window in product((-.035, -.015, 0., .012), (.50, .75, 1.), (.10, .13, .16)):
        settings = GuardedRolloutSettings(height, fraction, window)
        yield settings, partial(GuardedRollout, settings)


def fast_inverse_candidates():
    pulses = ((.39, .08, .10, .05, .60), (.39, .11, .14, .035, .95),
              (.50, .08, .11, .12, 0.), (.50, .11, .14, .035, .95),
              (.55, .11, .14, .035, .95), (.607, .11, .14, .25, 0.))
    for slew, pulse, height in product((180., 260., 300., 360.), pulses, (.008, .015, .026)):
        settings = FastOnsetSettings(slew, *pulse, minimum_push_height_m=height)
        yield settings, partial(FastWithInverseFallback, settings)
