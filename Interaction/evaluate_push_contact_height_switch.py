"""Validate height-specific improvements to push-phase force tracking."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, replace
from functools import partial
from itertools import product
import json
from pathlib import Path

import numpy as np

from Interaction.evaluate_push_contact_actuator_feedforward import evaluate_run, subgroup_report
from Interaction.evaluate_push_contact_feedforward_followup import (
    Arm, EARLY_KEY, MEDIAN_EARLY, load_arms, run,
)
from Interaction.evaluate_push_contact_pi import load_compliant_baseline, reference_peaks
from Interaction.evaluate_push_contact_prediction import compare_pairs, meets_late_metrics
from Interaction.push_contact_fast_onset import FastOnsetFeedforward, FastOnsetSettings
from Interaction.push_contact_low_height_followup import LowHeightSwitchSettings, shortlisted_candidates
from Interaction.push_contact_low_height_pulse import LowHeightPulseSettings, low_height_pulse_factory
from Interaction.simulate_push_contact_feedback import Case, make_cases, save_csv


TUNING_SEEDS = range(180, 188)
VALIDATION_SEEDS = range(820, 828)
HOLDOUT_SEEDS = range(850, 874)
LATE_KEY = 'latter_half_rmse_n_p95'
TARGET_HEIGHT = '0.02'
LOW_HEIGHT = '-0.04'
LOW_PULSE_FINALISTS = (
    LowHeightPulseSettings(),
    LowHeightPulseSettings(initial_n=.20, initial_s=.060, follow_n=.23, follow_s=.050),
)


@dataclass(frozen=True)
class SwitchSettings:
    slew_deg_s: float
    max_height_m: float
    floor_n: float
    boost_s: float
    recovery_s: float
    recovery_n: float
    pitch_capture_gain: float = 0.
    onset_reference_gain: float = 0.
    min_height_m: float = .008


class ContactHeightSwitch:
    """Latch the mode at the first detection using the measured contact height."""

    def __init__(self, settings, green_factory, fixture, count):
        self.settings = settings
        self.rollout = green_factory(fixture, count)
        cfg = FastOnsetSettings(settings.slew_deg_s, settings.floor_n, settings.boost_s,
                                settings.recovery_s, settings.recovery_n,
                                settings.pitch_capture_gain, settings.onset_reference_gain)
        self.pulse = FastOnsetFeedforward(cfg, fixture, count)
        self.slew_active = np.zeros(count, dtype=bool)
        self.latched = np.zeros(count, dtype=bool)

    def update(self, sample):
        first = sample.contact & ~self.latched
        self.latched |= first
        height = sample.push_height[first]
        self.slew_active[first] = (height >= self.settings.min_height_m) & (height <= self.settings.max_height_m)
        green = self.rollout.update(sample)
        pulse = self.pulse.update(sample)
        return np.where(self.slew_active, pulse, green)


def settings_grid():
    pulses = (
        (.39, .08, .09, .05, .50, 0.), (.39, .11, .09, .10, 0., 0.),
        (.50, .08, .11, .12, 0., 0.), (.50, .11, .14, .035, .95, 0.),
        (.50, .11, .14, .035, .95, .8), (.55, .11, .14, .19, .35, 0.),
        (.607, .08, .14, .25, 0., 0.), (.607, .11, .14, .25, 0., 0.),
        (.607, .11, .11, .18, .35, 0.), (.607, .13, .14, .25, 0., 0.),
        (.607, .11, .14, .32, 0., 0.), (.607, .09, .12, .21, .30, 0.),
    )
    for rate, height, pulse in product((180., 260.), (.032, .050), pulses):
        yield SwitchSettings(rate, height, *pulse)


def candidate(settings, green):
    return Arm('switch', 'switch', asdict(settings), partial(ContactHeightSwitch, settings, green.factory),
               settings.slew_deg_s)


def evaluate(arm, cohort, context, refs, peaks):
    data = run(arm, cohort, context)
    np.testing.assert_array_equal(data['reference_n'], refs)
    rows, stats = evaluate_run(cohort, data, peaks, context[1])
    return rows, stats, subgroup_report(rows)


def eligible(stats, groups, base, base_groups, heights=(TARGET_HEIGHT,)):
    useful = all(groups['height_m'][height][EARLY_KEY] <= base_groups['height_m'][height][EARLY_KEY] - .01
                 for height in heights)
    tail_limit = base[EARLY_KEY] + (-.010 if LOW_HEIGHT in heights else .003)
    whole = stats[EARLY_KEY] <= tail_limit and stats[MEDIAN_EARLY] <= base[MEDIAN_EARLY] + .003
    late_by_group = all(
        metrics[LATE_KEY] <= base_groups[key][group][LATE_KEY] + .015
        for key in ('height_m', 'push') for group, metrics in groups[key].items()
    )
    return bool(useful and whole and late_by_group and meets_late_metrics(stats, base, .005))


def development_inputs(context, green):
    inputs = {}
    for split, seeds in (('tune', TUNING_SEEDS), ('validation', VALIDATION_SEEDS)):
        cases = make_cases(seeds)
        base = run(green, cases, context)
        peaks = reference_peaks(base)
        rows, stats = evaluate_run(cases, base, peaks, context[1])
        inputs[split] = (cases, base['reference_n'], peaks, stats, subgroup_report(rows))
    return inputs


def assess_development(arm, context, inputs, heights):
    result = {'settings': arm.settings}
    for split, (cases, ref, peaks, base, base_groups) in inputs.items():
        _, stats, groups = evaluate(arm, cases, context, ref, peaks)
        result[split] = {'stats': stats, 'groups': groups, 'eligible': eligible(stats, groups, base, base_groups, heights)}
    result['eligible_both'] = all(result[split]['eligible'] for split in inputs)
    return result


def run_tuning(output, context, green):
    inputs = development_inputs(context, green)
    results, selected = [], {}
    for settings in settings_grid():
        arm = candidate(settings, green)
        rank_entry = assess_development(arm, context, inputs, (TARGET_HEIGHT,))
        row = {'settings': json.dumps(asdict(settings), sort_keys=True)}
        for split in inputs:
            report = rank_entry[split]
            stats, groups = report['stats'], report['groups']
            row.update({f'{split}_{key}': stats[key] for key in (EARLY_KEY, MEDIAN_EARLY, LATE_KEY)})
            row[f'{split}_20mm_p95_n'] = groups['height_m'][TARGET_HEIGHT][EARLY_KEY]
            row[f'{split}_eligible'] = report['eligible']
        results.append((rank_entry, row))
    for rate in (180., 260.):
        tested = [entry for entry, _ in results if entry['settings']['slew_deg_s'] == rate]
        selected[str(int(rate))] = min(tested, key=lambda entry: (
            not entry['eligible_both'], entry['validation']['groups']['height_m'][TARGET_HEIGHT][EARLY_KEY],
            entry['validation']['stats'][MEDIAN_EARLY]))
    output.mkdir(parents=True, exist_ok=True)
    save_csv(output / 'switch_sweep.csv', [line for _, line in results])
    selection = {'tuned': len(results), 'selected': selected, 'tuning_seeds': list(TUNING_SEEDS),
                 'validation_seeds': list(VALIDATION_SEEDS), 'held_out_seeds': list(HOLDOUT_SEEDS)}
    (output / 'selection.json').write_text(json.dumps(selection, indent=2) + '\n')
    print(f'Frozen {len(selected)} switch settings after {len(results)} two-split comparisons', flush=True)
    return selection


def low_candidate(settings, factory):
    return Arm('low_180', 'low', asdict(settings), factory, 180.)


def restore_low_candidate(settings, green):
    if 'mode' in settings:
        cfg = LowHeightSwitchSettings(**settings)
        return low_candidate(cfg, cfg)
    cfg = LowHeightPulseSettings(**settings)
    return low_candidate(cfg, low_height_pulse_factory(green.factory, cfg))


def combined_candidate(switch, low):
    return Arm('combined_260', 'combined', {'switch': asdict(switch), 'low': low.settings},
               partial(ContactHeightSwitch, switch, low.factory), switch.slew_deg_s)


def extend_low_selection(output, context, green, selection):
    inputs = development_inputs(context, green)
    high = replace(SwitchSettings(**selection['selected']['260']['settings']), min_height_m=.017)
    selection['selected_narrow_switch'] = assess_development(candidate(high, green), context, inputs, (TARGET_HEIGHT,))
    low_arms = [low_candidate(settings, factory) for settings, factory in shortlisted_candidates()]
    low_arms.extend(restore_low_candidate(asdict(settings), green) for settings in LOW_PULSE_FINALISTS)
    entries = []
    for arm in low_arms:
        low_report = assess_development(arm, context, inputs, (LOW_HEIGHT,))
        combined_report = assess_development(combined_candidate(high, arm), context, inputs,
                                             (LOW_HEIGHT, TARGET_HEIGHT))
        entries.append((low_report, combined_report))
    selected = min(entries, key=lambda pair: (
        not pair[0]['eligible_both'], not pair[1]['eligible_both'],
        pair[0]['validation']['stats'][EARLY_KEY], pair[0]['validation']['stats'][LATE_KEY],
    ))
    selection['low_candidates'] = [{'low': low, 'combined': combined} for low, combined in entries]
    selection['selected_low'], selection['selected_combined'] = selected
    (output / 'selection.json').write_text(json.dumps(selection, indent=2) + '\n')
    print(f'Frozen settings after {len(entries)} low-height comparisons', flush=True)
    return selection


def test(output, context, references, selection):
    green = references['green']
    cases, example = make_cases(HOLDOUT_SEEDS), [Case('variable', .02, 0)]
    base, nominal_base = run(green, cases, context), run(green, example, context)
    peaks, nominal_peaks = reference_peaks(base), reference_peaks(nominal_base)
    base_rows, base_stats = evaluate_run(cases, base, peaks, context[1])
    base_groups = subgroup_report(base_rows)
    arms = {**references, **{f'switch_{rate}': candidate(SwitchSettings(**cfg['settings']), green)
                             for rate, cfg in selection['selected'].items()}}
    criteria = {f'switch_{rate}': (cfg, (TARGET_HEIGHT,)) for rate, cfg in selection['selected'].items()}
    if 'selected_narrow_switch' in selection:
        narrow = selection['selected_narrow_switch']
        arms['narrow_260'] = candidate(SwitchSettings(**narrow['settings']), green)
        criteria['narrow_260'] = narrow, (TARGET_HEIGHT,)
    if 'selected_low' in selection:
        low = selection['selected_low']
        arms['low_180'] = restore_low_candidate(low['settings'], green)
        combined = selection['selected_combined']
        high_settings = SwitchSettings(**combined['settings']['switch'])
        arms['combined_260'] = combined_candidate(high_settings, arms['low_180'])
        criteria['low_180'] = low, (LOW_HEIGHT,)
        criteria['combined_260'] = combined, (LOW_HEIGHT, TARGET_HEIGHT)
    summaries, traces, all_rows = {}, {}, []
    for name, arm in arms.items():
        rows, stats, groups = evaluate(arm, cases, context, base['reference_n'], peaks)
        nominal_data = traces[name] = run(arm, example, context)
        ex, _ = evaluate_run(example, nominal_data, nominal_peaks, context[1])
        development, heights = criteria.get(name, ({}, ()))
        passes_development = development.get('eligible_both', False)
        passes_holdout = bool(heights) and eligible(stats, groups, base_stats, base_groups, heights)
        summaries[name] = {'settings': arm.settings, 'stats': stats, 'groups': groups,
                           'passes': passes_development and passes_holdout, 'passes_held_out': passes_holdout,
                           'nominal': ex[0], 'paired_vs_green': compare_pairs(base_rows, rows)}
        all_rows.extend({'method': name, **row} for row in rows)
    save_csv(output / 'held_out_trials.csv', all_rows)
    save_csv(output / 'nominal_traces.csv', [
        {'method': name, 'time_s': time, **{key: value[i, 0] for key, value in data.items()
                                          if key in ('hand_force_n', 'reference_n', 'opposition_n', 'actual_opposition_n')}}
        for name, data in traces.items() for i, time in enumerate(data['time_s'])
    ])
    (output / 'summary.json').write_text(json.dumps({'selection': selection, 'held_out_cases': len(cases),
                                                    'methods': summaries}, indent=2) + '\n')
    print(f'Completed comparison on {len(cases)} fresh pushes', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--incumbent', type=Path, required=True)
    parser.add_argument('--followup', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    which = parser.add_mutually_exclusive_group()
    which.add_argument('--training-only', action='store_true')
    which.add_argument('--held-out-only', action='store_true')
    which.add_argument('--extend-low-selection', action='store_true')
    args = parser.parse_args()
    _, _, fixture, gains, fit = load_compliant_baseline(args.baseline)
    _, _, known = load_arms(json.loads(args.incumbent.read_text()))
    selected = json.loads(args.followup.read_text())['selection']['selected']
    refs = {k: known[selected[name]['name']] for k, name in (
        ('green', 'guarded_rollout'), ('purple', 'fast_high_contact'))}
    context = fit, fixture, gains
    if args.held_out_only or args.extend_low_selection:
        selection = json.loads((args.output / 'selection.json').read_text())
    else:
        selection = run_tuning(args.output, context, refs['green'])
    if not args.held_out_only:
        selection = extend_low_selection(args.output, context, refs['green'], selection)
    if not (args.training_only or args.extend_low_selection):
        test(args.output, context, refs, selection)


if __name__ == '__main__':
    main()
