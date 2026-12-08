"""Detection-gated onset pulse with causal pitch capture for the simulator."""
from __future__ import annotations

from dataclasses import dataclass
from functools import partial
from itertools import product

import numpy as np

from Interaction.push_contact_onset_feedforward import OnsetPulseFeedforward, OnsetPulseSettings
from Interaction.simulate_push_contact_feedback import GRAVITY, MASS, OPPOSITION_MAX, TILT_MAX


@dataclass(frozen=True)
class FastOnsetSettings:
    command_slew_deg_s: float
    floor_n: float
    boost_s: float
    recovery_s: float
    recovery_n: float
    pitch_capture_gain: float = 0.
    onset_reference_gain: float = 0.
    minimum_push_height_m: float | None = None
    use_onset_fallback: bool = False


class FastOnsetFeedforward:
    def __init__(self, settings, _fixture, case_count):
        self.settings = settings
        self.onset_s = np.full(case_count, np.inf)
        self.floor_n = np.zeros(case_count)
        self.slew_active = np.zeros(case_count, dtype=bool)
        self.fallback = None
        if settings.use_onset_fallback:
            fallback_settings = OnsetPulseSettings(.23, .06, 0., .07, 0., minimum_floor_n=.18)
            self.fallback = OnsetPulseFeedforward(fallback_settings, _fixture, case_count)

    def update(self, sample):
        settings = self.settings
        first = sample.contact & np.isinf(self.onset_s)
        self.onset_s[first] = sample.time_s
        if settings.minimum_push_height_m is None:
            self.slew_active[first] = True
        else:
            # The direction of the initial contact moment changes across the
            # center of mass. Latch the observed side for the entire pulse.
            self.slew_active[first] = sample.push_height[first] >= settings.minimum_push_height_m
        # Freeze the first observed reference sample to avoid magnifying
        # subsequent measurement noise when picking the pulse amplitude.
        floor = settings.floor_n + settings.onset_reference_gain * (sample.reference[first] - .15)
        self.floor_n[first] = np.clip(floor, .16, OPPOSITION_MAX)
        elapsed = np.round(sample.time_s - self.onset_s, 6)
        boosted = sample.contact & (elapsed < settings.boost_s)
        boost = np.where(boosted, np.maximum(0., self.floor_n - sample.base_opposition), 0.)

        recovery_end_s = settings.boost_s + settings.recovery_s
        recovering = sample.contact & (elapsed >= settings.boost_s) & (elapsed < recovery_end_s - 1e-6)
        if settings.pitch_capture_gain:
            # Estimate residual opposition as the current pitch continues at
            # its observed rate for one attitude-response interval.
            coast = np.clip(sample.pitch + .05 * sample.pitch_rate, -TILT_MAX, TILT_MAX)
            surplus = np.maximum(0., -MASS * GRAVITY * np.tan(coast) - sample.base_opposition)
            recovery = np.minimum(.35, settings.recovery_n + settings.pitch_capture_gain * surplus)
        else:
            recovery = settings.recovery_n
        fade = np.clip((recovery_end_s - elapsed) / .02, 0., 1.)
        correction = boost - np.where(recovering, fade * recovery, 0.)
        nominal = self.fallback.update(sample) if self.fallback is not None else 0.
        return np.where(self.slew_active, correction, nominal)


def tuning_candidates():
    """Yield bounded pulse/capture settings and their simulator factories."""
    recoveries = ((0., 0., 0.), (.07, .05, 0.), (.11, .12, 0.), (.14, .25, 0.),
                  (.11, 0., .60), (.14, .035, .95))
    for slew, floor, boost, (window, pullback, capture) in product(
            (180., 240., 300., 360.), (.39, .50, OPPOSITION_MAX), (.05, .08, .11, .13), recoveries):
        settings = FastOnsetSettings(slew, floor, boost, window, pullback, capture)
        yield settings, partial(FastOnsetFeedforward, settings)
    for slew, floor, boost, (_, pullback, capture) in product(
            (240., 300., 360.), (.28, .35, .43), (.05, .07, .09), recoveries[1:2] + recoveries[4:]):
        settings = FastOnsetSettings(slew, floor, boost, .10, pullback, capture, onset_reference_gain=1.)
        yield settings, partial(FastOnsetFeedforward, settings)
    yield from gated_tuning_candidates()


def gated_tuning_candidates():
    """Yield a focused sweep with conservative treatment below the center of mass."""
    pulses = ((.39, .08, 0., 0., 0.), (.39, .11, 0., 0., 0.), (.50, .08, .11, .12, 0.),
              (.50, .11, .14, .035, .95), (OPPOSITION_MAX, .08, .14, .25, 0.),
              (OPPOSITION_MAX, .11, .14, .25, 0.))
    for slew, pulse, height, fallback in product(
            (180., 300., 360.), pulses, (-.006, .008), (False, True)):
        settings = FastOnsetSettings(slew, *pulse, minimum_push_height_m=height, use_onset_fallback=fallback)
        yield settings, partial(FastOnsetFeedforward, settings)
