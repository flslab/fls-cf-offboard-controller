"""Causal onset-timed opposition pulse for the compliant push comparison."""
from __future__ import annotations

from dataclasses import dataclass
from functools import partial
from itertools import product

import numpy as np

from Interaction.simulate_push_contact_feedback import OPPOSITION_MAX


@dataclass(frozen=True)
class OnsetPulseSettings:
    floor_n: float
    boost_s: float
    recovery_delay_s: float
    recovery_s: float
    recovery_n: float
    onset_reference_gain: float = 0.
    minimum_floor_n: float = .35


class OnsetPulseFeedforward:
    def __init__(self, settings, _fixture, case_count):
        self.settings = settings
        self.first_contact_s = np.full(case_count, np.inf)
        self.floor_n = np.zeros(case_count)

    def update(self, sample):
        settings = self.settings
        first = sample.contact & np.isinf(self.first_contact_s)
        self.first_contact_s[first] = sample.time_s
        # Latching the concurrent reference avoids chasing noise during the pulse.
        floor = settings.floor_n + settings.onset_reference_gain * (sample.reference[first] - .15)
        self.floor_n[first] = np.clip(floor, settings.minimum_floor_n, OPPOSITION_MAX)

        # The controller updates on a sampled clock. Rounded elapsed time keeps
        # switching aligned on a sample when the duration is exactly on the grid.
        elapsed_s = np.round(sample.time_s - self.first_contact_s, 6)
        boosted = sample.contact & (elapsed_s < settings.boost_s)
        recovery_start_s = settings.boost_s + settings.recovery_delay_s
        recovering = sample.contact & (elapsed_s >= recovery_start_s - 1e-6) & (
            elapsed_s < recovery_start_s + settings.recovery_s - 1e-6)
        boost = np.where(boosted, np.maximum(0., self.floor_n - sample.base_opposition), 0.)
        return boost - np.where(recovering, settings.recovery_n, 0.)


def tuning_candidates():
    """Generate fixed and observation-scaled pulses for fitting on tuning cases."""
    floors = ((.35, 0.), (.46, 0.), (.56, 0.), (OPPOSITION_MAX, 0.), (.46, 2.), (.56, 2.))
    recovery = ((0., 0., 0.), (0., .10, .08), (0., .10, .18), (0., .14, .18),
                (0., .14, .25), (0., .11, .35), (.02, .10, .14), (.02, .14, .25))
    for (floor, onset_gain), boost, (delay, duration, pullback) in product(
            floors, (.07, .10, .13, .15), recovery):
        settings = OnsetPulseSettings(floor, boost, delay, duration, pullback, onset_gain)
        yield settings, partial(OnsetPulseFeedforward, settings)

    for floor, boost, onset_gain, pullback in product(
            (.23, .26), (.05, .06, .08, .10), (0., 1.5), (0., .025)):
        settings = OnsetPulseSettings(floor, boost, 0., .07, pullback, onset_gain, minimum_floor_n=.18)
        yield settings, partial(OnsetPulseFeedforward, settings)
