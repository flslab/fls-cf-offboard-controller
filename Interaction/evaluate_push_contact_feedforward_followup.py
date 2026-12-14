"""Re-test stronger push-onset controllers against the frozen inverse-response pulse."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from hashlib import sha256
from importlib import import_module
import json
from pathlib import Path

import numpy as np

from Interaction.evaluate_push_contact_actuator_feedforward import (
    EARLY_KEY, evaluate_run, example_timing, profile_violations, subgroup_report,
)
from Interaction.evaluate_push_contact_pi import load_compliant_baseline, reference_peaks
from Interaction.evaluate_push_contact_prediction import compare_pairs, meets_late_metrics
from Interaction.push_contact_pulse_feedforward import InversePulseSettings
from Interaction.simulate_push_contact_feedback import Case, make_cases, save_csv, simulate


FAMILIES = {
    'guarded_rollout': 'Interaction.push_contact_guarded_rollout',
    'recovery': 'Interaction.push_contact_recovery_feedforward',
    'fast_onset': 'Interaction.push_contact_fast_onset',
    'fast_high_contact': 'Interaction.push_contact_guarded_rollout',
}
TUNE_SEEDS = range(180, 188)
VALIDATION_SEEDS = range(700, 708)
HOLDOUT_SEEDS = range(740, 764)
LATE_TOLERANCE_N = .005
MEDIAN_EARLY = 'absolute_error_at_reference_peak_n_median'


@dataclass(frozen=True)
class Arm:
    name: str
    family: str
    settings: dict
    factory: object = None
    slew_deg_s: float | None = None


def load_arms(previous):
    cfg = InversePulseSettings(**previous['selected']['pulse']['settings'])
    blue = Arm('blue', 'blue', {})
    incumbent = Arm('inverse', 'inverse', asdict(cfg), cfg)
    candidates = {}
    for family, module in FAMILIES.items():
        source = import_module(module)
        entries = source.fast_inverse_candidates() if family == 'fast_high_contact' else source.tuning_candidates()
        for settings, factory in entries:
            params = asdict(settings)
            name = f'{family}-{sha256(json.dumps(params, sort_keys=True).encode()).hexdigest()[:12]}'
            slew = params.get('command_slew_deg_s')
            branch = family
            if family == 'fast_onset':
                branch = 'fast_onset' if slew > 180. else 'onset_180'
            elif family == 'fast_high_contact' and slew == 180.:
                branch = 'high_contact_180'
            candidates[name] = Arm(name, branch, params, factory, slew)
    return blue, incumbent, candidates


def run(arm, cases, context, *, delay_s=0.):
    fit, fixture, gains = context
    return simulate(cases, fit, gains, fixture=fixture, extra_load_cell_delay_s=delay_s,
                    feedforward_factory=arm.factory, feedforward_slew_deg_s=arm.slew_deg_s)


def compare(arm, cases, context, peaks, reference):
    data = run(arm, cases, context)
    np.testing.assert_array_equal(data['reference_n'], reference)
    rows, report = evaluate_run(cases, data, peaks, context[1])
    return data, rows, report


def improves_early(new, incumbent):
    # Accept a material P95 improvement, or a material median improvement
    # when the tail remains within the same measurement scale.
    return (new[EARLY_KEY] <= incumbent[EARLY_KEY] - .005
            or (new[EARLY_KEY] <= incumbent[EARLY_KEY] + .005
                and new[MEDIAN_EARLY] <= incumbent[MEDIAN_EARLY] - .015))


def label(report, blue, incumbent):
    early_gain = improves_early(report, incumbent)
    if (early_gain and meets_late_metrics(report, blue, LATE_TOLERANCE_N)
            and meets_late_metrics(report, incumbent, LATE_TOLERANCE_N)
            and not additional_profile_violations(report, blue, incumbent)):
        return 'qualified'
    if early_gain or report[EARLY_KEY] < incumbent[EARLY_KEY]:
        return 'early_gain_only'
    return 'no_material_gain'


def additional_profile_violations(report, blue, incumbent):
    absolute = profile_violations(report, blue)
    inherited = profile_violations(incumbent, blue)
    return {
        profile: values for profile, values in absolute.items()
        if profile not in inherited or values['candidate_p95_n'] > inherited[profile]['candidate_p95_n'] + .005
    }


def ranked(report):
    return report[EARLY_KEY], report[MEDIAN_EARLY], report['latter_half_rmse_n_p95']


def build_split(seeds, blue, incumbent, context):
    cases = make_cases(seeds)
    base_data = run(blue, cases, context)
    peaks = reference_peaks(base_data)
    _, base = evaluate_run(cases, base_data, peaks, context[1])
    _, _, old = compare(incumbent, cases, context, peaks, base_data['reference_n'])
    return cases, peaks, base_data['reference_n'], base, old


def evaluate_on(arm, split, context):
    cases, peaks, ref, blue, incumbent = split
    _, _, report = compare(arm, cases, context, peaks, ref)
    return {'name': arm.name, 'family': arm.family, 'settings_json': json.dumps(arm.settings, sort_keys=True),
            'outcome': label(report, blue, incumbent),
            'profile_violations_json': json.dumps(additional_profile_violations(report, blue, incumbent)), **report}


def shortlist(rows, per_lane=12):
    order = sorted(rows, key=ranked)
    accepted = [row for row in order if row['outcome'] == 'qualified'][:per_lane]
    early = order[:per_lane]
    low_regression = sorted(order, key=lambda row: (
        len(json.loads(row['profile_violations_json'])), row['latter_half_rmse_n_p95'], row[EARLY_KEY]))[:5]
    by_name = {row['name']: row for row in accepted + early + low_regression}
    return list(by_name.values())


def tune(blue, incumbent, arms, context, output):
    train = build_split(TUNE_SEEDS, blue, incumbent, context)
    valid = build_split(VALIDATION_SEEDS, blue, incumbent, context)
    tune_rows, valid_rows, choices = [], [], {}
    groups = sorted({arm.family for arm in arms.values()})
    for group in groups:
        members = [arm for arm in arms.values() if arm.family == group]
        rows = []
        for index, arm in enumerate(members, 1):
            rows.append(evaluate_on(arm, train, context))
            if index % 50 == 0:
                print(f'{group}: {index}/{len(members)} tuned', flush=True)
        tune_rows.extend(rows)
        candidates = shortlist(rows)
        screened = [(row, evaluate_on(arms[row['name']], valid, context)) for row in candidates]
        valid_rows.extend(result for _, result in screened)
        passed = [(before, after) for before, after in screened
                  if before['outcome'] == after['outcome'] == 'qualified']
        tier = 'qualified' if passed else 'exploratory'
        # Keep one predeclared comparison per family even if it misses the gate.
        if passed:
            before, after = min(passed, key=lambda pair: ranked(pair[1]))
        else:
            before, after = min(screened, key=lambda pair: (
                pair[1]['outcome'] != 'qualified', len(json.loads(pair[1]['profile_violations_json'])),
                *ranked(pair[1])))
        choices[group] = {'name': after['name'], 'settings': arms[after['name']].settings,
                          'tuning': before, 'validation': after, 'status': tier}
        print(f'{group}: {len(rows)} settings, {len(screened)} validated, {tier}', flush=True)
    primary = [item for item in choices.values() if item['status'] == 'qualified']
    recommendation = min(primary, key=lambda item: ranked(item['validation']))['name'] if primary else None
    output.mkdir(parents=True, exist_ok=True)
    save_csv(output / 'tuning.csv', tune_rows)
    save_csv(output / 'validation.csv', valid_rows)
    selection = {'tuned': len(tune_rows), 'validated': len(valid_rows), 'selected': choices,
                 'primary_before_holdout': recommendation, 'tune_seeds': list(TUNE_SEEDS),
                 'validation_seeds': list(VALIDATION_SEEDS), 'holdout_seeds': list(HOLDOUT_SEEDS),
                 'profile_rule': ('Latter-half profile P95 may increase by at most 0.015 N over blue, '
                                  'or 0.005 N over the inverse if that profile already exceeded the blue guard.'),
                 'validation_blue': valid[3], 'validation_inverse': valid[4]}
    (output / 'selection.json').write_text(json.dumps(selection, indent=2) + '\n')
    return selection


def draw(output, traces, summaries, names, peak):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {'blue': '#106bc0', 'inverse': '#48646c', 'guarded_rollout': '#237763',
              'recovery': '#9d5929', 'fast_onset': '#884a9a', 'onset_180': '#8e7894',
              'fast_high_contact': '#287b48', 'high_contact_180': '#c6732b'}
    labels = {'blue': 'Contact force + hand tracking', 'inverse': 'Previous inverse-response pulse',
              'guarded_rollout': 'Height-gated actuator rollout', 'recovery': 'Pulse with state recovery',
              'fast_onset': 'Faster onset slew', 'onset_180': 'Onset pulse at 180°/s',
              'fast_high_contact': 'High-contact fast pulse', 'high_contact_180': 'High-contact pulse at 180°/s'}
    ref = traces['blue']
    time_ms = 1000. * ref['time_s']
    peak_ms = time_ms[peak]
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 7.2), layout='constrained')
    full, early, actual, cohort = axes.reshape(-1)
    for ax in (full, early):
        ax.plot(time_ms, ref['reference_n'][:, 0], '--', color='#242b34', lw=1.4, label='Virtual-object reference')
        ax.set_ylabel('Hand reaction force (N)')
        for name in names:
            ax.plot(time_ms, traces[name]['hand_force_n'][:, 0], lw=1.45, color=colors[name], label=labels[name])
    full.set(xlim=(0., 1080.), title='Same compliant push at +20 mm')
    full.legend(frameon=False, loc='upper right', fontsize=8)
    early.set(xlim=(70., 410.), title='First reference peak')
    for name in names:
        early.scatter(peak_ms, traces[name]['hand_force_n'][peak, 0], color=colors[name], s=21, zorder=4)
        actual.plot(time_ms, traces[name]['actual_opposition_n'][:, 0], lw=1.5, color=colors[name])
    actual.set(xlim=(0., 440.), title='Realized opposing thrust', ylabel='Horizontal thrust (N)')
    for ax in (full, early, actual):
        ax.axvline(peak_ms, color='#a1a7b0', lw=.85, ls=':')
        ax.set_xlabel('Time from push onset (ms)')
    groups = np.arange(2)
    width = .80 / len(names)
    keys = (EARLY_KEY, 'latter_half_rmse_n_p95')
    for index, name in enumerate(names):
        values = [summaries[name][key] for key in keys]
        bars = cohort.bar(groups + (index - (len(names) - 1) / 2.) * width, values, width,
                          color=colors[name])
        cohort.bar_label(bars, [f'{value:.3f}' for value in values], fontsize=7, padding=2)
    cohort.set(title='Fresh held-out pushes', ylabel='P95 error (N)', xticks=groups,
               xticklabels=('Error at first reference peak', 'Latter-half RMSE'))
    cohort.set_ylim(0., 1.20 * max(summaries[name][EARLY_KEY] for name in names))
    for ax in axes.reshape(-1):
        ax.spines[['top', 'right']].set_visible(False)
        ax.grid(axis='y', alpha=.22)
        ax.set_axisbelow(True)
    fig.suptitle('Push-onset force tracking after the inverse-response pulse', fontsize=15, fontweight='semibold')
    for ext in ('png', 'pdf'):
        fig.savefig(output / f'push_force_followup.{ext}', dpi=180)
    plt.close(fig)


def test(blue, incumbent, arms, context, selection, output):
    cases = make_cases(HOLDOUT_SEEDS)
    no_touch = [Case('light', 0., seed, touch=False) for seed in HOLDOUT_SEEDS]
    nominal = [Case('variable', .02, 0)]
    base = run(blue, cases, context)
    base_example = run(blue, nominal, context)
    peaks, example_peaks = reference_peaks(base), reference_peaks(base_example)
    reports, traces, details, trial_rows = {}, {}, {}, []
    selected = {'blue': blue, 'inverse': incumbent, **{
        family: arms[entry['name']] for family, entry in selection['selected'].items()
    }}
    for name, arm in selected.items():
        if name == 'blue':
            rows, report = evaluate_run(cases, base, peaks, context[1])
            blue_report = report
        else:
            _, rows, report = compare(arm, cases, context, peaks, base['reference_n'])
        if name == 'inverse':
            inverse_report, inverse_rows = report, rows
        trace = traces[name] = base_example if name == 'blue' else run(arm, nominal, context)
        example, _ = evaluate_run(nominal, trace, example_peaks, context[1])
        idle = run(arm, no_touch, context)
        reports[name] = report
        qualified = (name not in {'blue', 'inverse'}
                     and label(report, blue_report, inverse_report) == 'qualified')
        details[name] = {'settings': arm.settings, 'slew_deg_s': arm.slew_deg_s or 180.,
                         'held_out_qualified': qualified, 'tested_arm_id': arm.name,
                         'subgroups': subgroup_report(rows),
                         'profile_violations_vs_blue': profile_violations(report, blue_report),
                         'no_touch_nonzero_commands': int(np.count_nonzero(np.any(idle['opposition_n'] != 0., axis=0))),
                         'nominal': {**example[0], **example_timing(trace, int(example_peaks[0]))}}
        if name not in {'blue', 'inverse'}:
            details[name]['paired_vs_inverse'] = compare_pairs(inverse_rows, rows)
            details[name]['new_profile_violations_vs_inverse'] = additional_profile_violations(report, blue_report,
                                                                                              inverse_report)
        trial_rows.extend({'method': name, **row} for row in rows)
    report = {'selection': selection, 'held_out_cases': len(cases), 'held_out': reports, 'methods': details}
    (output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    save_csv(output / 'held_out_trials.csv', trial_rows)
    fields = ('reference_n', 'hand_force_n', 'opposition_n', 'actual_opposition_n', 'command_tilt_deg', 'tilt_deg',
              'pitch_rate_deg_s', 'contact_active')
    save_csv(output / 'nominal_traces.csv', [
        {'method': name, 'time_s': time, **{field: trace[field][index, 0] for field in fields}}
        for name, trace in traces.items() for index, time in enumerate(trace['time_s'])
    ])
    key = selection['primary_before_holdout']
    primary_family = next((family for family, entry in selection['selected'].items() if entry['name'] == key), None)
    plotted = list(dict.fromkeys(['blue', 'inverse']
                                 + ([primary_family] if primary_family else [])
                                 + [name for name in ('fast_high_contact', 'high_contact_180') if name in reports]))
    draw(output, traces, reports, plotted, int(example_peaks[0]))
    print(f'Completed follow-up holdout with {len(cases)} paired pushes per method', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--incumbent', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    order = parser.add_mutually_exclusive_group()
    order.add_argument('--training-only', action='store_true')
    order.add_argument('--held-out-only', action='store_true')
    args = parser.parse_args()
    previous = json.loads(args.incumbent.read_text())
    _, _, fixture, gains, fit = load_compliant_baseline(args.baseline)
    context = fit, fixture, gains
    blue, incumbent, arms = load_arms(previous)
    if args.held_out_only:
        selection = json.loads((args.output / 'selection.json').read_text())
    else:
        selection = tune(blue, incumbent, arms, context, args.output)
    if not args.training_only:
        test(blue, incumbent, arms, context, selection, args.output)


if __name__ == '__main__':
    main()
