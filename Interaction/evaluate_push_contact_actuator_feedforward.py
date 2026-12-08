"""Tune actuator-aware feedforward on compliant pushes and evaluate frozen selections."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from hashlib import sha256
from importlib import import_module
from itertools import islice
import json
from pathlib import Path
from typing import Callable

import numpy as np

from Interaction.evaluate_push_contact_pi import load_compliant_baseline, reference_peaks
from Interaction.evaluate_push_contact_prediction import compare_pairs, evaluate, meets_late_metrics
from Interaction.simulate_push_contact_feedback import Case, HandPreview, make_cases, save_csv, simulate


FAMILIES = {
    'pulse': 'Interaction.push_contact_pulse_feedforward',
    'actuator': 'Interaction.push_contact_actuator_feedforward',
    'onset': 'Interaction.push_contact_onset_feedforward',
}
TUNING_SEEDS = list(range(180, 188))
VALIDATION_SEEDS = list(range(400, 408))
HELD_OUT_SEEDS = list(range(600, 624))
EARLY_KEY = 'absolute_error_at_reference_peak_n_p95'
LATE_TOLERANCE_N = .005
PROFILE_LATE_TOLERANCE_N = .015
PROFILES = ('light', 'medium', 'strong', 'variable')
TRACE_FIELDS = ('reference_n', 'hand_force_n', 'opposition_n', 'actual_opposition_n',
                'preview_opposition_n', 'actuator_feedforward_n', 'tilt_deg', 'contact_active', 'limited')


@dataclass(frozen=True)
class Candidate:
    key: str
    family: str
    settings: dict
    factory: Callable


def get_candidates(families, limit=None):
    result = {}
    for family in families:
        module = import_module(FAMILIES[family])
        for settings, factory in islice(module.tuning_candidates(), limit):
            fingerprint = json.dumps(asdict(settings), sort_keys=True).encode()
            values = json.loads(fingerprint)
            key = f'{family}-{sha256(fingerprint).hexdigest()[:12]}'
            result[key] = Candidate(key, family, values, factory)
    return result


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def baseline_context(args):
    _, _, fixture, gains, fit = load_compliant_baseline(args.baseline)
    saved_prediction = json.loads(args.prior.read_text())
    hand = HandPreview(**saved_prediction['methods']['prediction']['prediction_settings'])
    return fixture, gains, fit, hand


def evaluate_run(cases, data, peaks, fixture):
    rows, report = evaluate(cases, data, peaks, fixture)
    active = data['time_s'][:, None] < data['release_s']
    limited = data['limited'].astype(bool)
    request_limited = np.count_nonzero(limited & active, axis=0) / np.count_nonzero(active, axis=0)
    peak_opposition = np.max(np.where(active, data['actual_opposition_n'], -np.inf), axis=0)
    for index, row in enumerate(rows):
        row['thrust_limit_fraction_during_push'] = float(request_limited[index])
        row['max_actual_opposing_thrust_n'] = float(peak_opposition[index])
    for key, values in (('thrust_limit_fraction_during_push', request_limited),
                        ('max_actual_opposing_thrust_n', peak_opposition)):
        median, p95 = np.percentile(values, [50, 95])
        report[key + '_median'] = float(median)
        report[key + '_p95'] = float(p95)
    for profile in PROFILES:
        profile_rows = [row['latter_half_rmse_n'] for row in rows if row['push'] == profile]
        if profile_rows:
            report[profile_late_key(profile)] = float(np.percentile(profile_rows, 95))
    return rows, report


def run_case_set(cases, context):
    fixture, gains, fit, hand = context
    blue = simulate(cases, fit, gains, fixture=fixture)
    peaks = reference_peaks(blue)
    _, blue_report = evaluate_run(cases, blue, peaks, fixture)
    prior = simulate(cases, fit, gains, fixture=fixture, hand_preview=hand)
    np.testing.assert_array_equal(prior['reference_n'], blue['reference_n'])
    _, prior_report = evaluate_run(cases, prior, peaks, fixture)
    return blue, peaks, {'blue': blue_report, 'prior_prediction': prior_report}


def candidate_report(candidate, cases, context, blue, peaks):
    fixture, gains, fit, _ = context
    run = simulate(cases, fit, gains, fixture=fixture, feedforward_factory=candidate.factory)
    np.testing.assert_array_equal(run['reference_n'], blue['reference_n'])
    _, report = evaluate_run(cases, run, peaks, fixture)
    return report


def rank(report):
    return (report[EARLY_KEY], report['absolute_error_at_reference_peak_n_median'],
            report['rmse_after_first_peak_n_p95'])


def qualifies(report, blue, tolerance_n=0.):
    return report[EARLY_KEY] < blue[EARLY_KEY] and meets_late_metrics(report, blue, tolerance_n)


def profile_late_key(profile):
    return f'{profile}_latter_half_rmse_n_p95'


def profile_violations(report, blue):
    failures = {}
    for profile in PROFILES:
        key = profile_late_key(profile)
        increase = report[key] - blue[key]
        if increase > PROFILE_LATE_TOLERANCE_N:
            failures[profile] = {'blue_p95_n': blue[key], 'candidate_p95_n': report[key],
                                 'increase_n': increase}
    return failures


def result_row(candidate, report, blue):
    return {
        'candidate': candidate.key, 'family': candidate.family,
        'settings_json': json.dumps(candidate.settings, sort_keys=True),
        'strict_pass': qualifies(report, blue),
        'within_5_mn': qualifies(report, blue, LATE_TOLERANCE_N),
        'profile_late_guard_pass': not profile_violations(report, blue),
        'overshoot_p95_within_blue': report['force_overshoot_n_p95'] <= blue['force_overshoot_n_p95'],
        **report,
    }


def shortlist(family_candidates, results, blue, size):
    best = sorted(family_candidates, key=lambda item: rank(results[item.key]))
    strict = [item for item in best if qualifies(results[item.key], blue)][:size]
    tolerated = [item for item in best
                 if qualifies(results[item.key], blue, LATE_TOLERANCE_N) and item not in strict][:size]
    profile_guarded = [
        item for item in best if qualifies(results[item.key], blue, LATE_TOLERANCE_N)
        and not profile_violations(results[item.key], blue)
    ][:size]
    lower_overshoot = [
        item for item in best if qualifies(results[item.key], blue, LATE_TOLERANCE_N)
        and results[item.key]['force_overshoot_n_p95'] <= blue['force_overshoot_n_p95']
    ][:size]
    # Include one unconstrained candidate to document the early/late trade-off.
    return list(dict.fromkeys(item.key for item in
                              [*profile_guarded, *strict, *tolerated, *lower_overshoot, *best[:1]]))


def select_family(keys, candidates, tuning, validation, tune_blue, valid_blue):
    for guarded in (True, False):
        for margin in (0., LATE_TOLERANCE_N):
            passing = [key for key in keys if qualifies(tuning[key], tune_blue, margin)
                       and qualifies(validation[key], valid_blue, margin)]
            if guarded:
                passing = [key for key in passing if not profile_violations(tuning[key], tune_blue)
                           and not profile_violations(validation[key], valid_blue)]
            if passing:
                winner = min(passing, key=lambda key: rank(validation[key]))
                return {
                    'candidate': winner, 'settings': candidates[winner].settings,
                    'late_tolerance_n': margin, 'tuning': tuning[winner], 'validation': validation[winner],
                    'selection_class': 'profile_guarded' if guarded else 'exploratory_aggregate_only',
                    'tuning_profile_violations': profile_violations(tuning[winner], tune_blue),
                    'validation_profile_violations': profile_violations(validation[winner], valid_blue),
                }
    return None


def primary_family(chosen):
    guarded = [name for name, info in chosen.items() if info['selection_class'] == 'profile_guarded']
    if not guarded:
        return None
    best = min(chosen[name]['validation'][EARLY_KEY] for name in guarded)
    comparable = [name for name in guarded if chosen[name]['validation'][EARLY_KEY] <= best + LATE_TOLERANCE_N]
    return min(comparable, key=lambda name: (chosen[name]['late_tolerance_n'], *rank(chosen[name]['validation'])))


def train_and_validate(args, candidates, context):
    tuning_cases = make_cases(TUNING_SEEDS)
    validation_cases = make_cases(VALIDATION_SEEDS)
    tuning_blue, tuning_peaks, tune_reference = run_case_set(tuning_cases, context)
    valid_blue, valid_peaks, valid_reference = run_case_set(validation_cases, context)
    tuning, validation, chosen = {}, {}, {}

    for family in args.families:
        family_candidates = [item for item in candidates.values() if item.family == family]
        if not family_candidates:
            raise ValueError(f'No candidates supplied for {family}')
        for index, candidate in enumerate(family_candidates, 1):
            tuning[candidate.key] = candidate_report(candidate, tuning_cases, context, tuning_blue, tuning_peaks)
            if index % 25 == 0:
                print(f'{family}: tuned {index}/{len(family_candidates)}', flush=True)
        keys = shortlist(family_candidates, tuning, tune_reference['blue'], args.shortlist_size)
        for key in keys:
            validation[key] = candidate_report(candidates[key], validation_cases, context, valid_blue, valid_peaks)
        choice = select_family(keys, candidates, tuning, validation, tune_reference['blue'], valid_reference['blue'])
        if choice is not None:
            chosen[family] = choice
        print(f'{family}: {len(family_candidates)} tuned, {len(keys)} validated, '
              f'{chosen.get(family, {}).get("candidate", "no qualifying selection")}', flush=True)

    out = args.output
    save_csv(out / 'tuning.csv', [result_row(candidates[key], report, tune_reference['blue'])
                                  for key, report in tuning.items()])
    save_csv(out / 'validation.csv', [result_row(candidates[key], report, valid_reference['blue'])
                                      for key, report in validation.items()])
    selection = {
        'baseline': str(args.baseline.resolve()), 'baseline_sha256': digest(args.baseline),
        'prior': str(args.prior.resolve()), 'prior_sha256': digest(args.prior),
        'seed_split': {'tuning': TUNING_SEEDS, 'validation': VALIDATION_SEEDS, 'held_out': HELD_OUT_SEEDS},
        'case_counts': {'tuning': len(tuning_cases), 'validation': len(validation_cases)},
        'primary_family': primary_family(chosen), 'profile_late_tolerance_n': PROFILE_LATE_TOLERANCE_N,
        'selection_rule': (
            'Early error P95 must beat blue on tuning and validation. Prefer all late RMSE summaries '
            'within the blue level on both splits, with no increase in altitude-support violations. '
            'For a primary recommendation, require every push profile to stay within 0.015 N of blue '
            'on latter-half RMSE P95 in both splits. In each family, allow 0.005 N in aggregate late metrics '
            'when no strict candidate qualifies. Report aggregate-only qualifying fallbacks as exploratory. '
            'Rank profile-guarded families by validation early P95, preferring exact aggregate matches '
            'among candidates within 0.005 N of the best early P95, before opening the held-out split.'
        ),
        'tuning_references': tune_reference, 'validation_references': valid_reference, 'selected': chosen,
        'tuned_candidates': len(tuning), 'validated_candidates': len(validation),
    }
    (out / 'selection.json').write_text(json.dumps(selection, indent=2) + '\n')
    return selection


def run_variant(name, cases, context, candidates, selected):
    fixture, gains, fit, prior = context
    if name == 'blue':
        return simulate(cases, fit, gains, fixture=fixture)
    if name == 'prior_prediction':
        return simulate(cases, fit, gains, fixture=fixture, hand_preview=prior)
    return simulate(cases, fit, gains, fixture=fixture,
                    feedforward_factory=candidates[selected[name]['candidate']].factory)


def subgroup_report(rows):
    metrics = ('absolute_error_at_reference_peak_n', 'rmse_through_first_peak_n',
               'rmse_after_first_peak_n', 'latter_half_rmse_n', 'force_overshoot_n', 'peak_tilt_deg')
    result = {}
    for field in ('push', 'height_m'):
        result[field] = {}
        for level in sorted({row[field] for row in rows}):
            group = [row for row in rows if row[field] == level]
            result[field][str(level)] = {
                'count': len(group),
                **{metric + '_p95': float(np.percentile([row[metric] for row in group], 95))
                   for metric in metrics},
            }
    return result


def example_timing(data, peak):
    time = data['time_s']

    def crossing(field, threshold):
        found = np.flatnonzero(data[field][:, 0] > threshold)
        return float(time[found[0]]) if len(found) else None

    return {
        'reference_peak_s': float(time[peak]),
        'detected_s': crossing('contact_active', .5),
        'requested_opposition_over_0_10_n_s': crossing('opposition_n', .10),
        'actual_opposition_over_0_10_n_s': crossing('actual_opposition_n', .10),
        'requested_opposition_at_peak_n': float(data['opposition_n'][peak, 0]),
        'actual_opposition_at_peak_n': float(data['actual_opposition_n'][peak, 0]),
    }


def held_out(args, candidates, selection, context):
    if (selection['baseline_sha256'] != digest(args.baseline)
            or selection['prior_sha256'] != digest(args.prior)
            or selection['seed_split']['held_out'] != HELD_OUT_SEEDS):
        raise ValueError('Inputs or held-out seeds differ from the sealed selection')
    selected = selection['selected']
    for name, entry in selected.items():
        candidate = candidates.get(entry['candidate'])
        if candidate is None or candidate.family != name or candidate.settings != entry['settings']:
            raise ValueError(f'Cannot reproduce frozen selection for {name}')

    fixture, *_ = context
    cases = make_cases(HELD_OUT_SEEDS)
    nominal = [Case('variable', .02, 0)]
    no_touch = [Case('light', 0., seed, touch=False) for seed in HELD_OUT_SEEDS]
    blue = run_variant('blue', cases, context, candidates, selected)
    nominal_blue = run_variant('blue', nominal, context, candidates, selected)
    peaks = reference_peaks(blue)
    nominal_peaks = reference_peaks(nominal_blue)
    peak = int(nominal_peaks[0])
    blue_rows, blue_report = evaluate_run(cases, blue, peaks, fixture)
    trace, reports, details, all_rows = {}, {}, {}, []

    for name in ('blue', 'prior_prediction', *selected):
        if name == 'blue':
            data, example, rows, report = blue, nominal_blue, blue_rows, blue_report
        else:
            data = run_variant(name, cases, context, candidates, selected)
            example = run_variant(name, nominal, context, candidates, selected)
            np.testing.assert_array_equal(data['reference_n'], blue['reference_n'])
            np.testing.assert_array_equal(example['reference_n'], nominal_blue['reference_n'])
            rows, report = evaluate_run(cases, data, peaks, fixture)
        example_rows, _ = evaluate_run(nominal, example, nominal_peaks, fixture)
        idle = run_variant(name, no_touch, context, candidates, selected)
        idle_requests = np.any(np.abs(idle['opposition_n']) > 1e-10, axis=0)
        all_rows.extend({'method': name, **row} for row in rows)
        trace[name], reports[name] = example, report
        violations = profile_violations(report, blue_report)
        selected_margin = selected[name]['late_tolerance_n'] if name in selected else 0.
        details[name] = {
            'nominal_example': {**example_rows[0], **example_timing(example, peak)},
            'paired_vs_blue': compare_pairs(blue_rows, rows),
            'strict_late_match': meets_late_metrics(report, blue_report),
            'late_match_with_5_mn': meets_late_metrics(report, blue_report, LATE_TOLERANCE_N),
            'late_match_under_selected_margin': meets_late_metrics(report, blue_report, selected_margin),
            'profile_late_guard_pass': not violations,
            'profile_late_violations': violations,
            'held_out_qualified': qualifies(report, blue_report, selected_margin) and not violations,
            'no_touch_nonzero_command_count': int(np.count_nonzero(idle_requests)),
            'subgroups': subgroup_report(rows),
        }

    result = {
        **selection, 'held_out_cases_per_method': len(cases), 'no_touch_cases_per_method': len(no_touch),
        'held_out': reports, 'methods': details, 'sealed_final_comparison': True,
    }
    primary = selection['primary_family']
    result['primary_held_out_qualified'] = details[primary]['held_out_qualified'] if primary else None
    out = args.output
    save_csv(out / 'held_out_trials.csv', all_rows)
    save_csv(out / 'example_trace.csv', [
        {'method': name, 'time_s': stamp, **{field: data[field][index, 0] if field in data else 0.
                                          for field in TRACE_FIELDS}}
        for name, data in trace.items() for index, stamp in enumerate(data['time_s'])
    ])
    (out / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
    make_plot(out, trace, peak, reports, selected)
    print(f'Wrote frozen comparison for {len(cases)} fresh pushes per method to {out}', flush=True)


def make_plot(output, traces, peak, reports, selected=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    labels = {'blue': 'Current blue', 'prior_prediction': 'Prior hand prediction',
              'pulse': 'Inverse-response pulse', 'actuator': 'Actuator-aware rollout', 'onset': 'Onset pulse'}
    for name, detail in (selected or {}).items():
        if detail['selection_class'] == 'exploratory_aggregate_only':
            labels[name] += ' (exploratory)'
    colors = {'blue': '#106bc0', 'prior_prediction': '#68737e', 'pulse': '#8c55a5',
              'actuator': '#157b67', 'onset': '#b66023'}
    blue = traces['blue']
    t = 1000. * blue['time_s']
    release = 1000. * blue['release_s'][0]
    peak_ms = t[peak]
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 7.3), layout='constrained')
    full, zoom, command, bars = axes.ravel()
    force_ref = np.where(t < release, blue['reference_n'][:, 0], np.nan)
    for ax in (full, zoom):
        ax.plot(t, force_ref, '--', color='#292e36', lw=1.4, label='Passive virtual object')
        for name, data in traces.items():
            force = data['hand_force_n'][:, 0]
            ax.plot(t, force, color=colors[name], lw=1.45, label=labels[name])
            if ax is zoom:
                ax.scatter(peak_ms, force[peak], s=18, color=colors[name], zorder=4)
        ax.set_ylabel('Hand reaction force (N)')
    full.set(title='Nominal compliant push at +20 mm', xlim=(0, release + 35))
    full.legend(frameon=False, fontsize=8)
    zoom.set(title='First reference peak', xlim=(max(0., peak_ms - 150.), peak_ms + 175.))
    command_end = min(release, peak_ms + 200.)
    for name, data in traces.items():
        command.plot(t, data['actual_opposition_n'][:, 0], color=colors[name], lw=1.45)
        command.plot(t, data['opposition_n'][:, 0], '--', color=colors[name], lw=1.0, alpha=.68)
    command.set(title='Opposing thrust at onset', ylabel='Opposing thrust (N)', xlim=(0., command_end))
    command.legend(handles=[Line2D([], [], color='#292e36', label='Actual'),
                            Line2D([], [], color='#292e36', ls='--', label='Requested')],
                   frameon=False, loc='upper right', fontsize=8)
    for ax in (full, zoom, command):
        ax.axvline(peak_ms, color='#9ba4ae', lw=1., ls=':')
        ax.set_xlabel('Time from push onset (ms)')

    keys = (EARLY_KEY, 'rmse_after_first_peak_n_p95', 'latter_half_rmse_n_p95')
    centers = np.arange(len(keys))
    width = .77 / len(reports)
    top = max(report[key] for report in reports.values() for key in keys)
    for index, (name, report) in enumerate(reports.items()):
        values = [report[key] for key in keys]
        group = bars.bar(centers + width * (index - (len(reports) - 1) / 2.), values,
                         width=.96 * width, color=colors[name])
        bars.bar_label(group, [f'{value:.3f}' for value in values], padding=2, fontsize=7)
    bars.set(title='Tracking errors on fresh held-out pushes', ylabel='95th percentile (N)',
             xticks=centers, xticklabels=('Error at\nfirst peak', 'RMSE after\nfirst peak', 'RMSE in\nlatter half'),
             ylim=(0., 1.21 * top))
    for ax in axes.ravel():
        ax.spines[['top', 'right']].set_visible(False)
        ax.grid(axis='y', alpha=.23)
        ax.set_axisbelow(True)
    fig.suptitle('Actuator-aware force feedforward', fontsize=16, fontweight='semibold')
    for extension in ('png', 'pdf'):
        fig.savefig(output / f'actuator_feedforward.{extension}', dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--prior', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--families', choices=FAMILIES, nargs='+', default=list(FAMILIES))
    parser.add_argument('--shortlist-size', type=int, default=6)
    parser.add_argument('--candidate-limit', type=int, help='Per-family candidate cap for development')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--training-only', action='store_true', help='Write a frozen selection without opening held-out seeds')
    mode.add_argument('--held-out-only', action='store_true', help='Evaluate an existing selection without retuning')
    args = parser.parse_args()
    if args.shortlist_size < 1 or (args.candidate_limit is not None and args.candidate_limit < 1):
        parser.error('Candidate and shortlist limits must be positive')
    args.families = list(dict.fromkeys(args.families))
    args.output.mkdir(parents=True, exist_ok=True)
    context = baseline_context(args)
    if args.held_out_only:
        selection = json.loads((args.output / 'selection.json').read_text())
        candidates = get_candidates(selection['selected'])
    else:
        candidates = get_candidates(args.families, args.candidate_limit)
        selection = train_and_validate(args, candidates, context)
    if not args.training_only:
        held_out(args, candidates, selection, context)


if __name__ == '__main__':
    main()
