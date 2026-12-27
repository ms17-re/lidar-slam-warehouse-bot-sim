"""Summarize only measured result files; infrastructure failures remain visible."""
import argparse
import csv
import hashlib
import json
import math
import platform
import statistics
from collections import defaultdict
from pathlib import Path


def wilson(successes, n):
    z = 1.96
    p = successes/n
    center = (p+z*z/(2*n))/(1+z*z/n)
    half = z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
    return max(0.0, center-half), min(1.0, center+half)


def completeness(config, trials):
    expected = {(c['name'], s) for c in config['conditions'] for s in config['seeds']}
    found = {(r['condition'], r['seed']) for r in trials if r['result_recorded']}
    missing = sorted(expected-found)
    return dict(expected_trials=len(expected), recorded_trials=len(found),
                missing=[dict(condition=c, seed=s) for c, s in missing], complete=not missing)


METRICS = ['collision_count', 'travel_time_s', 'path_length_m', 'position_rmse_m', 'heading_rmse_rad']


def summarize(grouped):
    table = []
    for name, rows in grouped.items():
        valid = [r for r in rows if r['valid']]
        n, successes = len(valid), sum(bool(r['success']) for r in valid)
        summary = dict(condition=name, attempted=len(rows), valid=n, invalid=len(rows)-n,
                       localization_valid=sum(bool(r['localization_valid']) for r in valid),
                       successful_missions=successes,
                       mission_success_rate=successes/n if n else None,
                       end_to_end_success_rate=successes/len(rows) if rows else None,
                       success_wilson_95=wilson(successes, n) if n else None)
        for metric in METRICS:
            # Failed attempts have partial time/path; keep them in raw trial data.
            selected = [r[metric] for r in valid if r[metric] is not None and
                        (metric not in ('position_rmse_m', 'heading_rmse_rad') or r['localization_valid']) and
                        (metric not in ('travel_time_s', 'path_length_m') or r['success'])]
            summary[metric + '_mean'] = statistics.mean(selected) if selected else None
            summary[metric + '_n'] = len(selected)
        table.append(summary)
    return table


def paired_differences(grouped):
    """Keep paired-seed validity visible; never replace an invalid pair with zero."""
    baseline = {r['seed']: r for r in grouped.get('baseline', [])}
    records = []
    for name, rows in grouped.items():
        if name == 'baseline':
            continue
        for row in rows:
            reference = baseline.get(row['seed'])
            usable = bool(reference and reference['valid'] and row['valid'])
            pair = dict(condition=name, seed=row['seed'], valid_pair=usable)
            pair['mission_success_delta'] = int(row['success'])-int(reference['success']) if usable else None
            for metric in METRICS:
                include = usable
                if metric in ('travel_time_s', 'path_length_m'):
                    include = include and row['success'] and reference['success']
                if metric in ('position_rmse_m', 'heading_rmse_rad'):
                    include = include and row['localization_valid'] and reference['localization_valid']
                pair[metric + '_delta'] = (row[metric]-reference[metric] if include and
                                            row[metric] is not None and reference[metric] is not None else None)
            records.append(pair)
    return records


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    grouped, trials, input_hashes = defaultdict(list), [], {}
    for spec_path in sorted(args.directory.glob('*/trial.json')):
        spec = json.loads(spec_path.read_text())
        input_hashes[str(spec_path.relative_to(args.directory))] = hashlib.sha256(spec_path.read_bytes()).hexdigest()
        result_path = spec_path.parent / 'result.json'
        result = json.loads(result_path.read_text()) if result_path.exists() else dict(valid=False, success=False)
        input_hashes[str(result_path.relative_to(args.directory))] = (
            hashlib.sha256(result_path.read_bytes()).hexdigest() if result_path.exists() else None)
        row = dict(condition=spec['condition']['name'], seed=spec['seed'],
                   result_recorded=result_path.exists(),
                   **{k: result.get(k) for k in ('valid', 'localization_valid', 'success', 'collision_count', 'travel_time_s',
                       'path_length_m', 'position_rmse_m', 'heading_rmse_rad', 'localization_coverage')})
        grouped[row['condition']].append(row)
        trials.append(row)
    if not trials:
        raise SystemExit('No measured trials found; no plots or metrics created.')
    expected_config = json.loads((args.directory / 'experiments.json').read_text())
    configured_names = [c['name'] for c in expected_config['conditions']]
    if set(grouped)-set(configured_names):
        raise SystemExit('Recorded condition names do not match the experiment configuration')
    grouped = {name: grouped[name] for name in configured_names if name in grouped}
    coverage = completeness(expected_config, trials)
    missing = coverage['missing']
    (args.directory / 'completeness.json').write_text(json.dumps(coverage, indent=2))
    with (args.directory / 'trials.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(trials[0]))
        writer.writeheader()
        writer.writerows(trials)
    table = summarize(grouped)
    paired = paired_differences(grouped)
    (args.directory / 'paired_seed_deltas.json').write_text(json.dumps(paired, indent=2))
    if paired:
        with (args.directory / 'paired_seed_deltas.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(paired[0]))
            writer.writeheader()
            writer.writerows(paired)
    (args.directory / 'summary.json').write_text(json.dumps(table, indent=2))
    columns = list(table[0])
    with (args.directory / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(table)
    md = ['| Condition | Valid / attempted | Success / valid | Success / attempted | Collisions mean | Time (s), successful | Path (m), successful | Position RMSE (m) | Heading RMSE (rad) |',
          '|---|---|---|---|---|---|---|---|---|']
    def fmt(x):
        return 'unavailable' if x is None else f'{x:.3f}'
    for r in table:
        values = [r['condition'], f"{r['valid']} / {r['attempted']}", fmt(r['mission_success_rate']),
                  fmt(r['end_to_end_success_rate'])]
        values += [fmt(r[m + '_mean']) for m in METRICS]
        md.append('| ' + ' | '.join(values) + ' |')
    note = ('Complete configured comparison.' if not missing else
            f'INCOMPLETE: {len(missing)} configured trials missing; see completeness.json. Baseline-only suites intentionally omit degraded trials.')
    (args.directory / 'results.md').write_text(note + '\n\n' + '\n'.join(md) + '\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    provenance = dict(python=platform.python_version(), matplotlib=matplotlib.__version__,
                      analyzer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                      input_files_sha256=input_hashes,
                      experiments_sha256=hashlib.sha256((args.directory / 'experiments.json').read_bytes()).hexdigest())
    for name in ('mission.json', 'manifest.json'):
        source = args.directory / name
        provenance[name + '_sha256'] = hashlib.sha256(source.read_bytes()).hexdigest() if source.exists() else None
    (args.directory / 'analysis_manifest.json').write_text(json.dumps(provenance, indent=2))
    fig, axes = plt.subplots(2, 3, figsize=(14, 8))
    units = dict(success='0 = failed, 1 = succeeded', collision_count='Detected episodes',
                 travel_time_s='Simulation seconds', path_length_m='Metres',
                 position_rmse_m='Metres', heading_rmse_rad='Radians')
    for ax, metric in zip(axes.flat, ['success', *METRICS]):
        tick_labels = []
        for i, (name, rows) in enumerate(grouped.items()):
            values = [float(r[metric]) for r in rows if r['valid'] and r[metric] is not None and
                      (metric not in ('position_rmse_m', 'heading_rmse_rad') or r['localization_valid']) and
                      (metric not in ('travel_time_s', 'path_length_m') or r['success'])]
            # Horizontal offsets show overlapping trial points; y values are unchanged.
            ax.scatter([i+0.065*(j-(len(values)-1)/2) for j in range(len(values))], values, alpha=0.75)
            if values:
                ax.scatter([i], [statistics.mean(values)], marker='_', s=180, color='black', zorder=5)
            tick_labels.append(f'{name}\nn={len(values)}')
        ax.set_xticks(range(len(grouped)), tick_labels, rotation=20, ha='right')
        ax.set_title(metric + (' (successful missions)' if metric in ('travel_time_s', 'path_length_m') else ' (valid missions)'))
        ax.set_ylabel(units[metric])
        if metric == 'success':
            ax.set_ylim(-0.05, 1.05)
            ax.set_yticks([0, 1])
        if metric == 'collision_count':
            ax.set_ylim(bottom=-0.05, top=max(1, ax.get_ylim()[1]))
        ax.grid(alpha=0.2)
    fig.suptitle('Recorded trial metrics: points = individual trials, black marks = means\nInvalid attempts are reported separately in the results table', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(args.directory / 'comparison.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()
