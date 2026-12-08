"""Evaluate one force controller across unknown contact heights."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, replace
from itertools import product
import json
from pathlib import Path

import numpy as np

from Interaction.evaluate_push_contact_actuator_feedforward import EARLY_KEY, evaluate_run
from Interaction.evaluate_push_contact_pi import load_compliant_baseline, reference_peaks
from Interaction.evaluate_push_contact_prediction import compare_pairs, meets_late_metrics
from Interaction.simulate_push_contact_feedback import CONTROL_PERIOD, Case, make_cases, save_csv, simulate


TUNING_SEEDS = range(180, 188)
VALIDATION_SEEDS = range(700, 708)
HOLDOUT_SEEDS = range(940, 964)
LATE_KEY = 'latter_half_rmse_n_p95'
MEDIAN_EARLY = 'absolute_error_at_reference_peak_n_median'


@dataclass(frozen=True)
class ForceSettings:
    proportional: float
    derivative_s: float
    target_feedforward: float
    lead_s: float = 0.
    onset_s: float = .13

    def __call__(self, _fixture, count):
        return ReferenceLead(self, count)


class ReferenceLead:
    """Briefly lead a rising force target using current and past samples."""

    def __init__(self, settings, count):
        self.cfg = settings
        self.previous_reference = np.zeros(count)
        self.reference_rate = np.zeros(count)
        self.onset = np.full(count, np.inf)

    def update(self, sample):
        rate = (sample.reference - self.previous_reference) / CONTROL_PERIOD
        self.reference_rate += .45 * (rate - self.reference_rate)
        self.previous_reference = sample.reference
        self.onset = np.where(sample.contact, np.minimum(self.onset, sample.time_s), self.onset)
        elapsed = sample.time_s - self.onset
        fade = np.clip((self.cfg.onset_s - elapsed) / .04, 0., 1.)
        return np.where(sample.contact, fade * np.clip(self.cfg.lead_s * self.reference_rate, 0., .24), 0.)


BASELINE = ForceSettings(0., .03, .9)


@dataclass(frozen=True)
class OnsetSettings:
    initial_n: float = .17
    initial_s: float = .05
    follow_n: float = .13
    follow_s: float = .03

    def __call__(self, _fixture, count):
        return OnsetPulse(self, count)


class OnsetPulse:
    def __init__(self, settings, count):
        self.cfg = settings
        self.onset = np.full(count, np.inf)

    def update(self, sample):
        self.onset = np.where(sample.contact, np.minimum(self.onset, sample.time_s), self.onset)
        elapsed = np.round(sample.time_s - self.onset, 6)
        primary = elapsed < self.cfg.initial_s
        active = sample.contact & (elapsed < self.cfg.initial_s + self.cfg.follow_s - 1e-9)
        request = np.where(primary, self.cfg.initial_n, self.cfg.follow_n)
        return np.where(active, request - sample.base_opposition, 0.)


TRACKED_PULSE = OnsetSettings()
FORCE_TUNED = ForceSettings(.35, .03, .35)
FORCE_REFINED = ForceSettings(.22, .035, .45)
FORCE_PULSE = OnsetSettings(.17, .05, .18, .04)


def simulate_force(cases, context, settings, pulse=None):
    fit, fixture, gains = context
    gains = replace(gains, proportional=settings.proportional, derivative_s=settings.derivative_s,
                    target_feedforward=settings.target_feedforward, pad_tracking_wn=0.)
    lead = settings if settings.lead_s else pulse
    return simulate(cases, fit, gains, fixture=fixture, use_contact_height=False, feedforward_factory=lead)


def simulate_tracked(cases, context, pulse=None):
    fit, fixture, gains = context
    return simulate(cases, fit, gains, fixture=fixture, use_contact_height=False, feedforward_factory=pulse)


def groups(rows):
    splits = ('height_m', 'push', 'height_and_push')
    by_group = {split: {} for split in splits}
    for row in rows:
        keys = (str(row['height_m']), row['push'], f"{row['height_m']}:{row['push']}")
        for split, key in zip(splits, keys):
            by_group[split].setdefault(key, []).append(row)
    return {split: {key: {name: float(np.percentile([row[metric] for row in cohort], 95))
                          for name, metric in ((EARLY_KEY, 'absolute_error_at_reference_peak_n'),
                                                (LATE_KEY, 'latter_half_rmse_n'))}
                    for key, cohort in parts.items()}
            for split, parts in by_group.items()}


def evaluate(cases, context, data, base_reference, peaks):
    np.testing.assert_array_equal(data['reference_n'], base_reference)
    rows, stats = evaluate_run(cases, data, peaks, context[1])
    return rows, stats, groups(rows)


def qualifies(stats, grouped, base, base_grouped):
    margins = {'height_m': .015, 'push': .015, 'height_and_push': .025}
    return bool(stats[EARLY_KEY] <= base[EARLY_KEY] - .010
                and stats[MEDIAN_EARLY] <= base[MEDIAN_EARLY] + .005
                and meets_late_metrics(stats, base, .005)
                and all(values[LATE_KEY] <= base_grouped[split][key][LATE_KEY] + margins[split]
                        for split, parts in grouped.items() for key, values in parts.items()))


def prepare(seeds, context):
    cases = make_cases(seeds)
    baseline = simulate_force(cases, context, BASELINE)
    refs = baseline['reference_n']
    peaks = reference_peaks(baseline)
    rows, stats, slices = evaluate(cases, context, baseline, refs, peaks)
    return cases, refs, peaks, rows, stats, slices


def settings_grid():
    for kp, kd, kff in product((0., .14, .35, .60), (0., .03, .06), (.73, .90, 1.07)):
        yield ForceSettings(kp, kd, kff)
    for kp, kff, lead, window in product((0., .14, .35), (.82, .90, .98), (.035, .065, .10), (.09, .15)):
        yield ForceSettings(kp, .03, kff, lead, window)
    for kp, kff in product((.20, .30, .35, .40, .50, .60), (.25, .30, .35, .40, .45, .50, .55)):
        yield ForceSettings(kp, .03, kff)


def develop(output, context):
    splits = {key: prepare(seeds, context) for key, seeds in (
        ('tuning', TUNING_SEEDS), ('validation', VALIDATION_SEEDS))}
    results = []
    for setting in settings_grid():
        run = {'settings': asdict(setting)}
        for split, (cases, refs, peaks, _, base, base_groups) in splits.items():
            data = simulate_force(cases, context, setting)
            _, stats, subgroups = evaluate(cases, context, data, refs, peaks)
            run[split] = {'stats': stats, 'groups': subgroups,
                          'qualifies': qualifies(stats, subgroups, base, base_groups)}
        results.append(run)
    selected = min(results, key=lambda run: (
        max(run[split]['stats']['beyond_altitude_support_count'] for split in splits),
        max(run[split]['stats'][LATE_KEY] > .22 for split in splits),
        not all(run[split]['qualifies'] for split in splits),
        max(run[split]['stats'][EARLY_KEY] for split in splits),
        max(run[split]['stats'][LATE_KEY] for split in splits),
    ))
    document = {'tuning_seeds': list(TUNING_SEEDS), 'validation_seeds': list(VALIDATION_SEEDS),
                'held_out_seeds': list(HOLDOUT_SEEDS), 'baselines': {
                    name: {'stats': data[4], 'groups': data[5]} for name, data in splits.items()},
                'settings_count': len(results), 'selection': selected}
    (output / 'selection.json').write_text(json.dumps(document, indent=2) + '\n')
    save_csv(output / 'sweep.csv', [{**run['settings'], **{
        f'{split}_{key}': run[split]['stats'][key] for split in splits for key in (EARLY_KEY, MEDIAN_EARLY, LATE_KEY)},
        **{f'{split}_qualifies': run[split]['qualifies'] for split in splits}} for run in results])
    print(f"Frozen {selected['settings']} after {len(results)} settings", flush=True)
    return document


def held_out(output, context, development):
    cases, refs, peaks, base_rows, base_stats, base_groups = prepare(HOLDOUT_SEEDS, context)
    fit, fixture, _ = context
    setting = ForceSettings(**development['selection']['settings'])
    tracked_base = simulate_tracked(cases, context)
    tracked_rows, tracked_stats, tracked_groups = evaluate(cases, context, tracked_base, refs, peaks)
    tuned_base = simulate_force(cases, context, FORCE_TUNED)
    tuned_rows, tuned_stats, tuned_groups = evaluate(cases, context, tuned_base, refs, peaks)
    arms = {'current_configured_law': simulate(cases, fit, fixture=fixture, use_contact_height=False),
            'force_baseline': simulate_force(cases, context, BASELINE),
            'selected': simulate_force(cases, context, setting),
            'force_tuned': tuned_base,
            'force_refined': simulate_force(cases, context, FORCE_REFINED),
            'force_onset': simulate_force(cases, context, FORCE_TUNED, FORCE_PULSE),
            'tracked_baseline': tracked_base,
            'tracked_onset': simulate_tracked(cases, context, TRACKED_PULSE)}
    all_rows, methods = [], {}
    for name, data in arms.items():
        rows, stats, grouped = evaluate(cases, context, data, refs, peaks)
        methods[name] = {'stats': stats, 'groups': grouped, 'paired_vs_force_baseline': compare_pairs(base_rows, rows)}
        all_rows.extend({'method': name, **row} for row in rows)
    selected = methods['selected']
    selected['passes_held_out'] = (not selected['stats']['beyond_altitude_support_count']
                                  and selected['stats'][LATE_KEY] <= .22
                                  and qualifies(selected['stats'], selected['groups'], base_stats, base_groups))
    selected['passes_development'] = all(development['selection'][s]['qualifies'] for s in ('tuning', 'validation'))
    tracked = methods['tracked_onset']
    tracked['paired_vs_tracked_baseline'] = compare_pairs(tracked_rows, [r for r in all_rows if r['method'] == 'tracked_onset'])
    tracked['passes_held_out'] = qualifies(tracked['stats'], tracked['groups'], tracked_stats, tracked_groups)
    for name in ('force_refined', 'force_onset'):
        arm = methods[name]
        arm['paired_vs_tuned_force_baseline'] = compare_pairs(tuned_rows, [r for r in all_rows if r['method'] == name])
        arm['passes_held_out'] = qualifies(arm['stats'], arm['groups'], tuned_stats, tuned_groups)
    no_touch = [Case(push, height, seed, False) for push, height, seed in (
        ('variable', -.04, 964), ('variable', 0., 965), ('variable', .04, 966))]
    for candidate, pulse in ((BASELINE, None), (setting, None), (FORCE_REFINED, None), (FORCE_TUNED, FORCE_PULSE)):
        data = simulate_force(no_touch, context, candidate, pulse)
        assert not np.any(data['contact_active'])
        assert not np.any(data['opposition_n'])
        assert not np.any(data['counter_moment_nm'])
    for candidate in (None, TRACKED_PULSE):
        data = simulate_tracked(no_touch, context, candidate)
        assert not np.any(data['contact_active'])
        assert not np.any(data['opposition_n'])
        assert not np.any(data['counter_moment_nm'])
    summary = {'held_out_trials_per_controller': len(cases), 'held_out_seeds': list(HOLDOUT_SEEDS),
               'no_touch_checks_per_force_controller': len(no_touch), 'selection': asdict(setting),
               'tracked_pulse_settings': asdict(TRACKED_PULSE), 'force_tuned_settings': asdict(FORCE_TUNED),
               'force_refined_settings': asdict(FORCE_REFINED), 'force_pulse_settings': asdict(FORCE_PULSE),
               'methods': methods}
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    save_csv(output / 'held_out_trials.csv', all_rows)
    print(f'Verified {len(cases)} paired, height-blind pushes per controller', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--development-only', action='store_true')
    group.add_argument('--held-out-only', action='store_true')
    args = parser.parse_args()
    _, _, fixture, gains, fit = load_compliant_baseline(args.baseline)
    context = fit, fixture, gains
    args.output.mkdir(parents=True, exist_ok=True)
    result = (json.loads((args.output / 'selection.json').read_text()) if args.held_out_only
              else develop(args.output, context))
    if not args.development_only:
        held_out(args.output, context, result)


if __name__ == '__main__':
    main()
