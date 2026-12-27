"""Export a completed, audited real traction batch for portfolio review."""
import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('directory', type=Path)
p.add_argument('--output', required=True, type=Path)
args = p.parse_args()
directory = args.directory.resolve()
for leaf, field in [('completeness.json', 'complete'), ('recording_audit.json', 'passed'),
                    ('treatment_audit.json', 'passed')]:
    if not json.loads((directory / leaf).read_text())[field]:
        raise SystemExit(f'Export blocked: {leaf} failed')
summary = json.loads((directory / 'summary.json').read_text())
config = json.loads((directory / 'experiments.json').read_text())
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=False)
for leaf in ('summary.json', 'summary.csv', 'trials.csv', 'results.md', 'comparison.png',
             'paired_seed_deltas.json', 'paired_seed_deltas.csv', 'completeness.json',
             'analysis_manifest.json', 'manifest.json', 'packages.lock.tsv', 'mission.json',
             'experiments.json', 'truth_paths.png', 'truth_paths_manifest.json',
             'recording_audit.json', 'treatment_audit.json'):
    shutil.copy2(directory / leaf, out / leaf)
table = ['| Condition | Valid / attempted | Success / valid | Collisions total | Successful time (sim s) | Successful path (m) | Position RMSE (m) | Heading RMSE (rad) |',
         '|---|---:|---:|---:|---:|---:|---:|---:|']
def number(v):
    return 'unavailable' if v is None else f'{v:.3f}'
for row in summary:
    table.append(f'| {row["condition"]} | {row["valid"]} / {row["attempted"]} | '
        f'{row["successful_missions"]} / {row["valid"]} | '
        f'{number(row["collision_count_mean"]*row["collision_count_n"]) if row["collision_count_n"] else "unavailable"} | '
        + ' | '.join(number(row[k + '_mean']) for k in ('travel_time_s', 'path_length_m', 'position_rmse_m', 'heading_rmse_rad')) + ' |')
failures, coverage, endpoints = [], [], []
for path in sorted(directory.glob('*/result.json')):
    result = json.loads(path.read_text())
    spec = json.loads((path.parent / 'trial.json').read_text())
    for goal in result.get('goals', []):
        position = goal.get('truth_goal_position_error_m')
        heading = goal.get('truth_goal_heading_error_rad')
        within = None if position is None or heading is None else (
            position <= result['mission']['position_tolerance_m'] and
            heading <= result['mission']['heading_tolerance_rad'])
        endpoints.append(dict(condition=spec['condition']['name'], seed=spec['seed'],
            valid=result.get('valid'), goal=goal['name'], outcome=goal['outcome'],
            truth_position_error_m=position, truth_heading_error_rad=heading,
            truth_within_tolerance=within,
            estimated_position_error_m=goal.get('estimated_goal_position_error_m'),
            estimated_heading_error_rad=goal.get('estimated_goal_heading_error_rad')))
    if result.get('valid'):
        coverage.append(result.get('localization_coverage'))
    if not result.get('valid') or not result.get('success'):
        leaf = path.parent.name + '_result.json'
        shutil.copy2(path, out / leaf)
        goals = result.get('goals', [])
        terminal = goals[-1] if goals else {}
        failures.append(f'* [{path.parent.name}]({leaf}): valid={result.get("valid")}, '
            f'last goal={terminal.get("name", "none")}, outcome={terminal.get("outcome", "none")}, '
            f'Nav2 status={terminal.get("nav2_status", "none")}, error={result.get("error", "none")}.')
attempts = sum(r['attempted'] for r in summary)
valid = sum(r['valid'] for r in summary)
success = sum(r['successful_missions'] for r in summary)
false_completions = sum(e['valid'] and e['outcome'] == 'succeeded' and
                        e['truth_within_tolerance'] is False for e in endpoints)
completed_goals = sum(e['valid'] and e['outcome'] == 'succeeded' for e in endpoints)
if endpoints:
    with (out / 'goal_endpoints.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(endpoints[0]))
        writer.writeheader()
        writer.writerows(endpoints)
intervals = '\n'.join(f'* {r["condition"]}: ' +
    ('unavailable' if r['success_wilson_95'] is None else
     f'{100*r["success_wilson_95"][0]:.1f}% to {100*r["success_wilson_95"][1]:.1f}%')
    + ' Wilson 95% interval for valid-mission success.' for r in summary)
text = f'''# Measured physical wheel-slip comparison

The complete batch `{directory.name}` contains **{attempts} attempts, {valid} valid
missions and {success} successful four-goal missions**. Each condition used the
same ordered receiving, packing, dispatch and home goals and seeds
`{config['seeds']}`. The baseline was collected fresh in this batch and passed
the five-trial gate before degraded trials. Earlier noise/density results are
separate and are not pooled into these measurements.

{chr(10).join(table)}

Success is evaluated using Nav2 terminal status and the unchanged estimated-pose
tolerance. Actual goal endpoint errors are separately retained in each result.
Time/path means include successful missions only. If no mission succeeds, those
means are unavailable, not zero. Localization columns average per-trial RMSE
where coverage is adequate; failures may have shorter observation windows, so
these are not equal-duration localization comparisons. All valid-trial
localization coverage values: `{coverage}`. The exported trial table preserves
partial failure time/path. Attempted-trial success rates and uncertainty are in
[summary.json](summary.json).

The separate [truth endpoint audit](goal_endpoints.csv) records every attempted
goal's actual and estimated errors. Of {completed_goals} goals marked succeeded
in valid trials, {false_completions} were outside the same position/heading
limits according to simulator truth. This audit does not retroactively change
the predefined Nav2/estimated-pose success criterion; it exposes disagreement
between reported completion and actual target attainment.

{intervals}

## Physical treatment and observed failures

Nominal driven-wheel friction is 1.0; treatments use 0.05 and 0.01 for both
`mu` and `mu2`. These dimensionless coefficients are deliberately severe and
do not specify a percentage slip ratio or real floor material. The
[fixed-command calibration](../wheel_slip_calibration/README.md) measured wheel
odometry/chassis-motion divergence before mission collection.

The saved map and physical geometry are unchanged. No crates were added, and
LiDAR noise remained nominal. The treatment audit verifies that generated robot
files differ only in the four intended coefficient fields, and that world,
Nav2 and bridge files are identical. Wheel odometry remains wheel based.
Ground truth is evaluation only; neither Nav2 nor AMCL receives it.

{chr(10).join(failures) if failures else 'No invalid attempts or navigation failures were recorded in this batch.'}

Failure records retain terminal actions, elapsed simulation time, actual and
estimated endpoint errors and diagnostics. A failed mission ends at the first
failed goal. Keep mission outcome separate from localization accuracy; AMCL's
LiDAR corrections can partly compensate for wheel-odometry error.

## Evidence, reproduction and limits

* [Metric plots](comparison.png), [truth paths](truth_paths.png),
  [trial CSV](trials.csv) and [paired-seed deltas](paired_seed_deltas.csv).
* [Recording audit](recording_audit.json): required streams and independent
  offline contact counts checked against recorded outcomes.
* [Treatment audit](treatment_audit.json), [collection manifest](manifest.json),
  [analysis manifest](analysis_manifest.json), [package lock](packages.lock.tsv),
  [experiment configuration](experiments.json) and [mission](mission.json).
* [Export provenance](export_manifest.json) records this reporting script and
  the source result/specification hashes used for the endpoint audit.

Raw MCAP rosbags, generated SDF/YAML, console logs and sampled telemetry remain
in `artifacts/{directory.name}`. Preserve that directory separately before
publishing or cleaning build artifacts; these exports do not replace raw data.
Reproduce using `run_wheel_slip.cmd` or `bash scripts/run_benchmark.sh slip`
after building on Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic. See the
[protocol](../../docs/WHEEL_SLIP.md) for calibration and analysis commands.

Five trials per condition give wide uncertainty. This small static warehouse,
globally symmetric low traction, simplified unloaded rigid-body model and
software OpenGL execution do not establish physical-robot performance.
Gazebo seeds are controlled; Nav2/AMCL internal randomness and scheduling are
not bitwise controlled. The work integrates existing algorithms and contributes
the experimental framework; it does not implement SLAM or Nav2 algorithms.
'''
(out / 'README.md').write_text(text)
(out / 'export_manifest.json').write_text(json.dumps(dict(
    script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    source_files_sha256={str(path.relative_to(directory)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted([*directory.glob('*/result.json'), *directory.glob('*/trial.json'),
                            directory/'summary.json', directory/'mission.json'])}), indent=2))
print(out)
