"""Compare a causal hand-motion force prediction with the compliant blue controller."""
from __future__ import annotations

import argparse
from dataclasses import asdict
from itertools import product
import json
from pathlib import Path

import numpy as np

from Interaction.evaluate_push_contact_pi import load_compliant_baseline, peak_metrics, reference_peaks, summarize
from Interaction.simulate_push_contact_feedback import (
    Case, HandPreview, RELEASE_THRESHOLD, make_cases, save_csv, simulate,
)


def evaluate(cases, data, peaks, fixture):
    rows = peak_metrics(cases, data, peaks, fixture)
    time = data['time_s'][:, None]
    ref = data['reference_n']
    release = data['release_s']
    late = (time >= .5 * release) & (time < release) & (ref >= RELEASE_THRESHOLD)
    error = data['hand_force_n'] - ref
    latter_half = np.sqrt(np.sum(np.where(late, error**2, 0.), axis=0) / np.sum(late, axis=0))
    report = summarize(rows)
    median, p95 = np.percentile(latter_half, [50, 95])
    report.update(latter_half_rmse_n_median=float(median), latter_half_rmse_n_p95=float(p95))
    for row, rmse in zip(rows, latter_half):
        row['latter_half_rmse_n'] = float(rmse)
    return rows, report


LATE_METRICS = ('rmse_after_first_peak_n_median', 'rmse_after_first_peak_n_p95',
                'latter_half_rmse_n_median', 'latter_half_rmse_n_p95')
LATE_TOLERANCE_N = .005


def meets_late_metrics(candidate, blue, tolerance_n=0.):
    return (candidate['beyond_altitude_support_count'] <= blue['beyond_altitude_support_count']
            and all(candidate[key] <= blue[key] + tolerance_n for key in LATE_METRICS))


def prediction_settings():
    for horizon, gain, window, accel, recovery in product(
        (.04, .07, .10, .13), (.35, .70, 1.20, 1.80), (.11, .15, .19), (0., 1.), (0., .08)
    ):
        yield HandPreview(horizon, gain, window, accel_weight=accel, recovery_s=recovery)
    for horizon, gain, window, scale in product(
        (.07, .10, .13), (.20, .35, .70), (.08, .12, .16), (.25, .50, .75, 1.25, 1.50)
    ):
        yield HandPreview(horizon, gain, window, recovery_s=.08, recovery_scale=scale)
    for horizon, gain, window, scale, delay in product(
        (.06, .09, .12), (.35, .65, 1.05), (.10, .14, .18), (.50, 1., 1.50), (.06, .10, .14)
    ):
        yield HandPreview(horizon, gain, window, recovery_s=.08, recovery_scale=scale, recovery_delay_s=delay)


def compare_pairs(blue, prediction):
    results = {}
    for metric in ('absolute_error_at_reference_peak_n', 'rmse_after_first_peak_n', 'latter_half_rmse_n'):
        delta = np.array([b[metric] - a[metric] for a, b in zip(blue, prediction)])
        results[metric] = {
            'difference_median_n': float(np.median(delta)),
            'difference_p95_n': float(np.percentile(delta, 95)),
            'improved_fraction': float(np.mean(delta < 0.)),
            'worsened_by_more_than_0_01_n_fraction': float(np.mean(delta > .01)),
        }
    return results


def nominal_command_timing(blue, prediction):
    time = blue['time_s']
    added = prediction['preview_opposition_n'][:, 0]

    def onset(mask):
        ticks = np.flatnonzero(mask)
        return float(time[ticks[0]]) if len(ticks) else None

    return {
        'first_positive_preview_over_0_01_n_s': onset(added > .01),
        'first_opposition_over_0_10_n_blue_s': onset(blue['opposition_n'][:, 0] > .10),
        'first_opposition_over_0_10_n_prediction_s': onset(prediction['opposition_n'][:, 0] > .10),
        'peak_positive_preview_n': float(np.max(added)),
    }


def make_plot(output, traces, peak, summaries):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {'blue': '#106bc0', 'conservative': '#8e62aa', 'prediction': '#16846f'}
    labels = {'blue': 'Current blue', 'conservative': 'Conservative prediction', 'prediction': 'Stronger prediction'}
    blue = traces['blue']
    time = 1000. * blue['time_s']
    release = 1000. * blue['release_s'][0]
    peak_ms = time[peak]
    reference = np.where(time < release, blue['reference_n'][:, 0], np.nan)
    fig, axes = plt.subplots(2, 2, figsize=(11.2, 7.1), layout='constrained')
    full, zoom, command, errors = axes.ravel()
    for ax in (full, zoom):
        ax.plot(time, reference, '--', color='#252b34', lw=1.45, label='Passive virtual object')
        for name, data in traces.items():
            force = data['hand_force_n'][:, 0]
            ax.plot(time, force, color=colors[name], lw=1.7, label=labels[name])
            if ax is zoom:
                ax.scatter(peak_ms, force[peak], s=23, color=colors[name], zorder=4)
        ax.set_ylabel('Hand reaction force (N)')
    full.set(xlim=(0, release + 35), title='Nominal compliant push at +20 mm')
    full.legend(frameon=False, fontsize=8, loc='upper right')
    zoom.set(xlim=(max(0, peak_ms - 160), peak_ms + 165), title='First reference peak')

    for name, data in traces.items():
        command.plot(time, data['opposition_n'][:, 0], color=colors[name], lw=1.7, label=labels[name])
    preview = traces[list(traces)[-1]]['preview_opposition_n'][:, 0]
    command.plot(time, preview, ':', color='#626d79', lw=1.6, label='Stronger prediction correction')
    command.set(xlim=(0, 440), title='Requested opposing thrust at onset', ylabel='Opposing thrust (N)')
    command_top = max(np.max(data['opposition_n'][time <= 440., 0]) for data in traces.values())
    command.set_ylim(min(0., np.min(preview)) - .022, command_top + .13)
    command.legend(frameon=False, fontsize=8, loc='upper left')
    for ax in (full, zoom, command):
        ax.axvline(peak_ms, color='#9ba4ae', lw=1., ls=':')
        ax.set_xlabel('Time from push onset (ms)')

    metrics = ('absolute_error_at_reference_peak_n_p95', 'rmse_after_first_peak_n_p95', 'latter_half_rmse_n_p95')
    x = np.arange(len(metrics))
    width = .69 / len(summaries)
    offsets = width * (np.arange(len(summaries)) - (len(summaries) - 1) / 2.)
    for name, offset in zip(summaries, offsets):
        values = [summaries[name][key] for key in metrics]
        bars = errors.bar(x + offset, values, width=width, color=colors[name], label=labels[name])
        errors.bar_label(bars, [f'{v:.3f}' for v in values], fontsize=8, padding=3)
    errors.set(title='Tracking errors across held-out pushes', ylabel='95th percentile (N)',
               xticks=x, xticklabels=('Error at\nfirst peak', 'RMSE after\nfirst peak', 'RMSE in\nlatter half'))
    errors.set_ylim(0, 1.36 * max(summaries[name][key] for name in summaries for key in metrics))
    errors.legend(frameon=False, fontsize=8, loc='upper right')
    for ax in axes.ravel():
        ax.spines[['top', 'right']].set_visible(False)
        ax.grid(axis='y', alpha=.22)
        ax.set_axisbelow(True)
    fig.suptitle('Anticipating the first force peak from hand motion', fontsize=16, fontweight='semibold')
    for extension in ('png', 'pdf'):
        fig.savefig(output / f'hand_force_prediction.{extension}', dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    saved, compliant, fixture, gains, fit = load_compliant_baseline(args.baseline)
    tune_cases = make_cases(saved['tuning_seeds'])
    test_cases = make_cases(saved['held_out_seeds'])
    tune_blue = simulate(tune_cases, fit, gains, fixture=fixture)
    tune_peaks = reference_peaks(tune_blue)
    _, base_tuning = evaluate(tune_cases, tune_blue, tune_peaks, fixture)

    ledger, ranked = [], []
    for settings in prediction_settings():
        data = simulate(tune_cases, fit, gains, fixture=fixture, hand_preview=settings)
        _, report = evaluate(tune_cases, data, tune_peaks, fixture)
        strict = meets_late_metrics(report, base_tuning)
        keep = meets_late_metrics(report, base_tuning, LATE_TOLERANCE_N)
        ledger.append({**asdict(settings), **report, 'meets_late_metrics_strict': strict,
                       'meets_late_metrics_with_tolerance': keep})
        if keep:
            ranked.append((report, settings))
    if not ranked:
        raise ValueError('No prediction candidate matched the blue controller on late tracking in tuning')

    def rank(pair):
        return (pair[0]['absolute_error_at_reference_peak_n_p95'], pair[0]['rmse_after_first_peak_n_p95'])

    strict_candidates = [pair for pair in ranked if meets_late_metrics(pair[0], base_tuning)]
    stronger = min(ranked, key=rank)
    selected = {}
    if strict_candidates:
        conservative = min(strict_candidates, key=rank)
        if conservative != stronger:
            selected['conservative'] = conservative
    selected['prediction'] = stronger
    print(f'Tested {len(ledger)} prediction settings, {len(strict_candidates)} matched strict late metrics in tuning',
          flush=True)

    blue = simulate(test_cases, fit, gains, fixture=fixture)
    peaks = reference_peaks(blue)
    blue_rows, blue_report = evaluate(test_cases, blue, peaks, fixture)
    original = compliant['methods']['coordinated']['force_rmse_n_p95']
    if not np.isclose(blue_report['force_rmse_n_p95'], original, rtol=0., atol=1e-10):
        raise ValueError('The saved baseline and reproduced blue force RMSE differ')

    nominal = [Case('variable', .02, 0)]
    nominal_blue = simulate(nominal, fit, gains, fixture=fixture)
    example_peak = reference_peaks(nominal_blue)
    blue_example, _ = evaluate(nominal, nominal_blue, example_peak, fixture)
    summaries = {'blue': blue_report}
    traces = {'blue': nominal_blue}
    saved_rows = [{'method': 'blue', **row} for row in blue_rows]
    method_details = {}
    no_touch = [Case('light', 0., seed, touch=False) for seed in saved['held_out_seeds']]
    for name, (tuning, settings) in selected.items():
        predicted = simulate(test_cases, fit, gains, fixture=fixture, hand_preview=settings)
        np.testing.assert_array_equal(predicted['reference_n'], blue['reference_n'])
        pred_rows, report = evaluate(test_cases, predicted, peaks, fixture)
        summaries[name] = report
        saved_rows.extend({'method': name, **row} for row in pred_rows)
        trace = traces[name] = simulate(nominal, fit, gains, fixture=fixture, hand_preview=settings)
        example, _ = evaluate(nominal, trace, example_peak, fixture)
        no_touch_data = simulate(no_touch, fit, gains, fixture=fixture, hand_preview=settings)
        activated = np.any(no_touch_data['preview_opposition_n'] != 0., axis=0)
        method_details[name] = {
            'prediction_settings': asdict(settings), 'tuning': tuning,
            'held_out_late_metrics_matched_strictly': meets_late_metrics(report, blue_report),
            'held_out_late_metrics_matched_with_tolerance': meets_late_metrics(report, blue_report, LATE_TOLERANCE_N),
            'held_out_paired_differences': compare_pairs(blue_rows, pred_rows),
            'no_touch_preview_activation_count': int(np.count_nonzero(activated)),
            'nominal_example': example[0], 'nominal_command_timing': nominal_command_timing(nominal_blue, trace),
        }
    result = {
        'baseline_source': str(args.baseline.resolve()), 'fixture': asdict(fixture),
        'unchanged_gains': asdict(gains), 'tuning_count': len(ledger),
        'candidates_meeting_strict_late_metrics_in_tuning': len(strict_candidates),
        'candidates_meeting_late_tolerance_in_tuning': len(ranked),
        'tuning_cases': len(tune_cases), 'held_out_cases_per_method': len(test_cases),
        'late_metrics': LATE_METRICS, 'late_tolerance_n': LATE_TOLERANCE_N,
        'selection': ('Lowest tuning P95 absolute error at the first reference peak among candidates '
                      'whose late RMSE summaries stayed within the selected margin and whose count of '
                      'altitude-support violations did not increase.'),
        'tuning_blue': base_tuning, 'held_out': summaries, 'methods': method_details,
        'no_touch_cases_per_method': len(no_touch), 'nominal_blue': blue_example[0],
    }
    args.output.mkdir(parents=True, exist_ok=True)
    save_csv(args.output / 'prediction_sweep.csv', ledger)
    save_csv(args.output / 'held_out_trials.csv', saved_rows)
    save_csv(args.output / 'example_trace.csv', [
        {'method': name, 'time_s': ts, **{field: trace[field][i, 0] if field in trace else 0. for field in
          ('reference_n', 'hand_force_n', 'opposition_n', 'preview_opposition_n',
           'preview_current_force_n', 'preview_forecast_force_n')}}
        for name, trace in traces.items() for i, ts in enumerate(trace['time_s'])
    ])
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
    make_plot(args.output, traces, int(example_peak[0]), summaries)
    print(f'Wrote held-out results for {len(test_cases)} pushes per method to {args.output}')


if __name__ == '__main__':
    main()
