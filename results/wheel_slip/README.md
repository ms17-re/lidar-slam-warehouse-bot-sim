# Measured physical wheel-slip comparison

The complete batch `wheel_slip_001` contains **15 attempts, 14 valid
missions and 5 successful four-goal missions**. Each condition used the
same ordered receiving, packing, dispatch and home goals and seeds
`[11, 22, 33, 44, 55]`. The baseline was collected fresh in this batch and passed
the five-trial gate before degraded trials. Earlier noise/density results are
separate and are not pooled into these measurements.

| Condition | Valid / attempted | Success / valid | Collisions total | Successful time (sim s) | Successful path (m) | Position RMSE (m) | Heading RMSE (rad) |
|---|---:|---:|---:|---:|---:|---:|---:|
| baseline | 5 / 5 | 5 / 5 | 0.000 | 73.155 | 28.686 | 0.099 | 0.016 |
| traction_mu005 | 4 / 5 | 0 / 4 | 0.000 | unavailable | unavailable | 1.156 | 1.205 |
| traction_mu001 | 5 / 5 | 0 / 5 | 2.000 | unavailable | unavailable | 0.931 | 0.717 |

Success is evaluated using Nav2 terminal status and the unchanged estimated-pose
tolerance. Actual goal endpoint errors are separately retained in each result.
Time/path means include successful missions only. If no mission succeeds, those
means are unavailable, not zero. Localization columns average per-trial RMSE
where coverage is adequate; failures may have shorter observation windows, so
these are not equal-duration localization comparisons. All valid-trial
localization coverage values: `[1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]`. The exported trial table preserves
partial failure time/path. Attempted-trial success rates and uncertainty are in
[summary.json](summary.json).

The separate [truth endpoint audit](goal_endpoints.csv) records every attempted
goal's actual and estimated errors. Of 28 goals marked succeeded
in valid trials, 8 were outside the same position/heading
limits according to simulator truth. This audit does not retroactively change
the predefined Nav2/estimated-pose success criterion; it exposes disagreement
between reported completion and actual target attainment.

* baseline: 56.6% to 100.0% Wilson 95% interval for valid-mission success.
* traction_mu005: 0.0% to 49.0% Wilson 95% interval for valid-mission success.
* traction_mu001: 0.0% to 43.4% Wilson 95% interval for valid-mission success.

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

* [traction_mu001_seed11](traction_mu001_seed11_result.json): valid=True, last goal=packing, outcome=nav2_failed, Nav2 status=6, error=none.
* [traction_mu001_seed22](traction_mu001_seed22_result.json): valid=True, last goal=packing, outcome=collision, Nav2 status=5, error=none.
* [traction_mu001_seed33](traction_mu001_seed33_result.json): valid=True, last goal=packing, outcome=nav2_failed, Nav2 status=6, error=none.
* [traction_mu001_seed44](traction_mu001_seed44_result.json): valid=True, last goal=packing, outcome=nav2_failed, Nav2 status=6, error=none.
* [traction_mu001_seed55](traction_mu001_seed55_result.json): valid=True, last goal=packing, outcome=collision, Nav2 status=5, error=none.
* [traction_mu005_seed11](traction_mu005_seed11_result.json): valid=False, last goal=none, outcome=none, Nav2 status=none, error=bt_navigator lifecycle did not become active.
* [traction_mu005_seed22](traction_mu005_seed22_result.json): valid=True, last goal=packing, outcome=nav2_failed, Nav2 status=6, error=none.
* [traction_mu005_seed33](traction_mu005_seed33_result.json): valid=True, last goal=receiving, outcome=goal_tolerance_failed, Nav2 status=4, error=none.
* [traction_mu005_seed44](traction_mu005_seed44_result.json): valid=True, last goal=packing, outcome=nav2_failed, Nav2 status=6, error=none.
* [traction_mu005_seed55](traction_mu005_seed55_result.json): valid=True, last goal=packing, outcome=nav2_failed, Nav2 status=6, error=none.

Failure records retain terminal actions, elapsed simulation time, actual and
estimated endpoint errors and diagnostics. A failed mission ends at the first
failed goal. Keep mission outcome separate from localization accuracy; AMCL's
LiDAR corrections can partly compensate for wheel-odometry error.

## Evidence, reproduction and limits

Recorded-data animations: [mission comparison GIF](gifs/wheel_slip_missions.gif)
and [traction calibration GIF](gifs/wheel_slip_calibration.gif).
These are telemetry replays, not simulator screen recordings; see
[selection, playback timing and reproduction](gifs/README.md).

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
in `artifacts/wheel_slip_001`. Preserve that directory separately before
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
