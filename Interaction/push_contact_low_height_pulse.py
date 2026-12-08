"""Two-stage opposition request for detected contact below the center of mass."""
from __future__ import annotations

from dataclasses import dataclass
from functools import partial

import numpy as np


@dataclass(frozen=True)
class LowHeightPulseSettings:
    max_height_m: float = -.031
    initial_n: float = .30
    initial_s: float = .05
    follow_n: float = .20
    follow_s: float = .03


class LowHeightPulse:
    def __init__(self, base_factory, settings, fixture, case_count):
        self.base = base_factory(fixture, case_count)
        self.settings = settings
        self.onset_s = np.full(case_count, np.inf)
        self.enabled = np.zeros(case_count, dtype=bool)

    def update(self, sample):
        base = self.base.update(sample)
        first_contact = sample.contact & np.isinf(self.onset_s)
        self.onset_s[first_contact] = sample.time_s
        self.enabled[first_contact] = sample.push_height[first_contact] < self.settings.max_height_m

        elapsed_s = np.round(sample.time_s - self.onset_s, 6)
        active = sample.contact & self.enabled
        initial = active & (elapsed_s < self.settings.initial_s)
        follow_end_s = self.settings.initial_s + self.settings.follow_s
        follow = active & (elapsed_s >= self.settings.initial_s) & (elapsed_s + 1e-9 < follow_end_s)
        return np.where(initial, self.settings.initial_n - sample.base_opposition,
                        np.where(follow, self.settings.follow_n - sample.base_opposition, base))


def low_height_pulse_factory(base_factory, settings=LowHeightPulseSettings()):
    """Wrap an existing feedforward factory with a bounded low-contact pulse."""
    return partial(LowHeightPulse, base_factory, settings)
