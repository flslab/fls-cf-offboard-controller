"""Compare contact-force P and I gains against a saved compliant-push baseline."""
from __future__ import annotations

import argparse
from dataclasses import asdict, fields, replace
from itertools import product
import json
from pathlib import Path

import numpy as np
from scipy.signal import find_peaks

from Interaction.offline_braking_selector import FrozenTiltModel
from Interaction.simulate_push_contact_feedback import (
    Case, Fixture, Gains, RELEASE_THRESHOLD, make_cases, metrics, save_csv, simulate,
)


P_GAINS = (0., .025, .05, .075, .10, .125, .175, .25, .40, .60, .90, 1.25, 1.75, 2.50, 3.50)
I_GAINS_S_INV = (0., .05, .10, .20, .35, .50, .75, 1., 2., 3.5, 5., 8., 12., 16.)
REFERENCE_PEAK_PROMINENCE_N = .02
PEAK_SEARCH_AFTER_REFERENCE_S = .18


def load_compliant_baseline(path):
    saved = json.loads(path.read_text())
    compliant = saved['fixtures']['compliant']
    fixture = Fixture(**compliant['fixture'])
    blue = Gains(**compliant['methods']['coordinated']['gains'])
    fit = FrozenTiltModel(**{field.name: saved['attitude_fit'][field.name] for field in fields(FrozenTiltModel)})
    return saved, compliant, fixture, blue, fit


def reference_peaks(data):
    """Find the first prominent reference peak before fixture withdrawal."""
    time = data['time_s']
    peaks = []
    for column, release in enumerate(data['release_s']):
        reference = data['reference_n'][time < release, column]
        found, _ = find_peaks(reference, prominence=REFERENCE_PEAK_PROMINENCE_N)
        if not len(found):
            raise ValueError(f'Reference has no prominent peak before withdrawal in case {column}')
        peaks.append(int(found[0]))
    return np.asarray(peaks)


def peak_metrics(cases, data, peaks, fixture):
    time = data['time_s']
    rows = metrics(cases, data, fixture=fixture)
    for col, (row, peak) in enumerate(zip(rows, peaks)):
        peak_time = time[peak]
        reference = data['reference_n'][:, col]
        force = data['hand_force_n'][:, col]
        error = force - reference
        early = slice(0, peak + 1)
        active = time < data['release_s'][col]
        later = (time > peak_time) & active & (reference >= RELEASE_THRESHOLD)
        search = np.flatnonzero(active & (time <= peak_time + PEAK_SEARCH_AFTER_REFERENCE_S))
        response_peak = int(search[np.argmax(force[search])])
        row.update(
            reference_peak_ms=float(1000. * peak_time),
            reference_peak_n=float(reference[peak]),
            force_at_reference_peak_n=float(force[peak]),
            force_deficit_at_reference_peak_n=float(-error[peak]),
            absolute_error_at_reference_peak_n=float(abs(error[peak])),
            rmse_through_first_peak_n=float(np.sqrt(np.mean(error[early]**2))),
            rmse_after_first_peak_n=float(np.sqrt(np.mean(error[later]**2))),
            response_peak_n=float(force[response_peak]),
            response_peak_ms=float(1000. * time[response_peak]),
            response_peak_delay_ms=float(1000. * (time[response_peak] - peak_time)),
            thrust_limit_fraction_through_first_peak=float(np.mean(data['limited'][early, col])),
        )
    return rows


def summarize(rows):
    report = {}
    for name in ('absolute_error_at_reference_peak_n', 'rmse_through_first_peak_n',
                 'rmse_after_first_peak_n', 'force_rmse_n', 'force_overshoot_n',
                 'thrust_limit_fraction_through_first_peak', 'peak_tilt_deg'):
        median, p95 = np.percentile([row[name] for row in rows], [50, 95])
        report[name + '_median'] = float(median)
        report[name + '_p95'] = float(p95)
    report['response_peak_delay_ms_median'] = float(np.median([row['response_peak_delay_ms'] for row in rows]))
    report['beyond_altitude_support_count'] = sum(row['beyond_altitude_support'] for row in rows)
    return report


def select_gains(ledger):
    baseline = ledger[0]
    limit = baseline['beyond_altitude_support_count']

    def rank(row):
        return (row['absolute_error_at_reference_peak_n_p95'], row['rmse_after_first_peak_n_p95'])

    selected = {'blue': baseline}
    for name in ('p_only', 'i_only', 'pi'):
        family = [row for row in ledger if row['family'] == name]
        within_support = [row for row in family if row['beyond_altitude_support_count'] <= limit]
        # If a family cannot match baseline tilt feasibility, retain its least
        # affected result and keep the explicit failure count in the report.
        selected[name] = min(within_support or family,
                             key=lambda row: (row['beyond_altitude_support_count'], *rank(row)))
        if name == 'pi':
            peak_priority = min(family, key=rank)
            if peak_priority is not selected[name]:
                selected['pi_peak_priority'] = peak_priority
    return selected


def make_plot(output, baseline_data, traces, summaries, peak):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {'blue': '#106bc0', 'p_only': '#b55132', 'i_only': '#148071', 'pi': '#8e62aa',
              'pi_peak_priority': '#777f88'}
    labels = {'blue': 'Current blue', 'p_only': '+ P', 'i_only': '+ I', 'pi': '+ P and I',
              'pi_peak_priority': '+ P and I (peak priority)'}
    time = 1000. * baseline_data['time_s']
    release = 1000. * baseline_data['release_s'][0]
    reference = np.where(time < release, baseline_data['reference_n'][:, 0], np.nan)
    fig, axes = plt.subplots(2, 2, figsize=(11.2, 7.), layout='constrained')
    full, zoom, early, after = axes.ravel()
    for ax in (full, zoom):
        ax.plot(time, reference, '--', color='#252b34', lw=1.5, label='Passive virtual object')
        ax.axvline(time[peak], lw=1., ls=':', color='#9ba4ae')
        for name, data in traces.items():
            reaction = data['hand_force_n'][:, 0]
            ax.plot(time, reaction, color=colors[name], label=labels[name], lw=1.55)
            if ax is zoom:
                ax.scatter(time[peak], reaction[peak], color=colors[name], s=17, zorder=4)
        ax.set_xlabel('Time from push onset (ms)')
        ax.set_ylabel('Hand reaction force (N)')
    force_top = max(np.nanmax(reference), *(np.max(data['hand_force_n']) for data in traces.values()))
    full.set(title='Nominal compliant push at +20 mm', xlim=(0., release + 40.),
             ylim=(-.025 * force_top, 1.34 * force_top))
    zoom.set(title='First reference peak', xlim=(max(0., time[peak] - 150.), time[peak] + 180.))
    full.legend(frameon=False, fontsize=8, loc='upper right')
    names = list(summaries)
    for ax, key, title in (
        (early, 'absolute_error_at_reference_peak_n_p95', 'Absolute error at the reference peak'),
        (after, 'rmse_after_first_peak_n_p95', 'Tracking RMSE after the first peak'),
    ):
        values = [summaries[name][key] for name in names]
        bars = ax.bar(range(len(names)), values, .6, color=[colors[name] for name in names])
        ax.bar_label(bars, [f'{value:.3f}' for value in values], fontsize=8, padding=3)
        ax.set(title=title, ylabel='95th percentile (N)', ylim=(0, 1.17 * max(values)),
               xticks=range(len(names)), xticklabels=[labels[name].replace(' (', '\n(') for name in names])
    for ax in axes.ravel():
        ax.spines[['top', 'right']].set_visible(False)
        ax.grid(axis='y', alpha=.22)
        ax.set_axisbelow(True)
    fig.suptitle('Adding force-error P and I to the compliant push controller', fontsize=15, fontweight='semibold')
    for extension in ('png', 'pdf'):
        fig.savefig(output / f'first_force_peak_pi.{extension}', dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    saved, compliant, fixture, blue, fit = load_compliant_baseline(args.baseline)
    if blue.proportional or blue.integral_s_inv:
        raise ValueError('Expected a compliant baseline with zero force-error P and I gains')
    tuning_cases = make_cases(saved['tuning_seeds'])
    held_out_cases = make_cases(saved['held_out_seeds'])
    tune_blue = simulate(tuning_cases, fit, blue, fixture=fixture)
    tuning_peaks = reference_peaks(tune_blue)
    ledger = []
    for kp, ki in product(P_GAINS, I_GAINS_S_INV):
        gains = replace(blue, proportional=kp, integral_s_inv=ki)
        data = simulate(tuning_cases, fit, gains, fixture=fixture) if kp or ki else tune_blue
        family = 'pi' if kp and ki else 'p_only' if kp else 'i_only' if ki else 'blue'
        ledger.append({'family': family, 'kp': kp, 'ki_s_inv': ki,
                       **summarize(peak_metrics(tuning_cases, data, tuning_peaks, fixture))})
    selected = select_gains(ledger)
    print(f'Tested {len(ledger)} gain configurations', flush=True)

    held_blue = simulate(held_out_cases, fit, blue, fixture=fixture)
    held_peaks = reference_peaks(held_blue)
    nominal_case = [Case('variable', .02, 0)]
    summaries, traces, selected_rows, example_rows = {}, {}, [], []
    for name, row in selected.items():
        gains = replace(blue, proportional=row['kp'], integral_s_inv=row['ki_s_inv'])
        data = held_blue if name == 'blue' else simulate(held_out_cases, fit, gains, fixture=fixture)
        cases = peak_metrics(held_out_cases, data, held_peaks, fixture)
        selected_rows.extend({'method': name, **case} for case in cases)
        trace = traces[name] = simulate(nominal_case, fit, gains, fixture=fixture)
        nominal_peaks = reference_peaks(trace)
        summaries[name] = {'gains': asdict(gains), 'tuning': row, **summarize(cases),
                           'nominal_example': peak_metrics(nominal_case, trace, nominal_peaks, fixture)[0]}
        for t, ref, force in zip(trace['time_s'], trace['reference_n'][:, 0], trace['hand_force_n'][:, 0]):
            example_rows.append({'method': name, 'time_s': t, 'reference_n': ref, 'hand_force_n': force})

    original = compliant['methods']['coordinated']['force_rmse_n_p95']
    if not np.isclose(summaries['blue']['force_rmse_n_p95'], original, atol=1e-10, rtol=0.):
        raise ValueError('The saved baseline and reproduced blue force RMSE differ')
    args.output.mkdir(parents=True, exist_ok=True)
    save_csv(args.output / 'gain_sweep.csv', ledger)
    save_csv(args.output / 'held_out_trials.csv', selected_rows)
    save_csv(args.output / 'example_trace.csv', example_rows)
    report = {
        'baseline_source': str(args.baseline.resolve()), 'tuning_count': len(ledger), 'fixture': asdict(fixture),
        'tuning_cases': len(tuning_cases), 'held_out_cases_per_method': len(held_out_cases),
        'peak_definition': 'First reference local maximum with prominence of at least 0.02 N before withdrawal.',
        'comparison_at_peak': 'Absolute hand-force error at the same timestamp as the reference peak.',
        'response_peak_window_s': PEAK_SEARCH_AFTER_REFERENCE_S,
        'selection': ('Minimize tuning P95 absolute error at the reference peak for each gain family while '
                      'keeping the baseline count of modeled altitude-support violations. '
                      'Peak-priority PI reports the unconstrained selection.'),
        'methods': summaries,
    }
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    make_plot(args.output, traces['blue'], traces, summaries, int(reference_peaks(traces['blue'])[0]))
    print(f'Wrote held-out comparison for {len(held_out_cases)} cases per method to {args.output}')


if __name__ == '__main__':
    main()
