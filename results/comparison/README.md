# Measured warehouse comparison — 2026-12-26

The complete configured batch is recorded in `artifacts/comparison_001`: **25 attempted trials, 24 valid completed missions, one invalid startup**. Each condition used the same ordered receiving→packing→dispatch→home mission and planned seeds `[11,22,33,44,55]`. Every valid mission succeeded with zero detected collision episodes and 100% timestamp-matched localization sample coverage. No invalid attempt was retried or silently replaced.

| Condition | Valid / attempted | Success / valid | Success / attempted | Detected collisions, total | Mean time (sim s) | Mean path (m) | Mean position RMSE (m) | Mean heading RMSE (rad) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Nominal, LiDAR σ = 0.01 m | 5 / 5 | 100% | 100% | 0 | 73.239 | 28.730 | 0.105 | 0.016 |
| LiDAR σ = 0.05 m | 4 / 5 | 100% | 80% | 0 | 72.935 | 28.608 | 0.102 | 0.020 |
| LiDAR σ = 0.10 m | 5 / 5 | 100% | 100% | 0 | 74.260 | 28.632 | 0.110 | 0.021 |
| Three added crates | 5 / 5 | 100% | 100% | 0 | 75.357 | 28.872 | 0.102 | 0.017 |
| Six added crates | 5 / 5 | 100% | 100% | 0 | 80.015 | 29.080 | 0.106 | 0.020 |

Time/path means include successful missions; localization columns are means of per-trial RMSE, using the registered fixed world/map alignment. All valid missions succeeded in this batch, so no failed-motion partial paths enter these means. Invalid trials contribute neither zero error nor zero travel time. The success Wilson 95% interval is 56.6%–100% for each 5/5 valid group and 51.0%–100% for the 4/4 valid group. This is a small descriptive experiment, not a general reliability guarantee.

In these runs, six crates were associated with approximately **6.776 extra simulation seconds (9.3%)** and **0.350 m extra mean path length** relative to the batch's baseline. Increased noise did not cause a navigation failure among the valid missions, but this does not establish that noise has no effect: sample sizes are small, nominal simulator odometry is optimistic, and localization RMSE and heading RMSE vary separately from goal completion. The controller's strict goal acceptance and the environment are described in [the protocol](../../docs/PROTOCOL.md).

The crates were absent when the map was saved. They changed physical geometry, while map_server/AMCL continued using the same frozen map. Density levels use nested positions per seed. The layout illustration shows the actual generated seed-11 worlds; the path figure uses recorded simulator truth and deliberately retains the frozen map as its background.

## Invalid startup and failure history

`noise_5cm_seed11` sent no goals because the runner could not confirm the BT navigator's active lifecycle state within its startup deadline. The server log showed activation; the underlying readiness-confirmation discrepancy remains unresolved. It is recorded as infrastructure-invalid rather than a navigation failure or a successful zero-error mission. There is no evidence here that LiDAR noise caused this startup issue. See [the retained result](invalid_noise_5cm_seed11.json). The end-to-end attempted-trial success rate for that group is therefore 80%, not 100%.

Earlier exploratory failures in `artifacts/baseline_001`—an internal action acknowledgement timeout and a final heading just outside the benchmark tolerance—were preserved separately. Nav2 configuration was stabilized before this full batch. The preliminary five-success baseline in `results/baseline` is also separate and is not pooled into this comparison.

## Evidence and reproduction

* [Metric plots](comparison.png), [actual truth paths](truth_paths.png), and [archived scenario layouts](scenario_layouts.png).
* [Trial CSV](trials.csv), [summary JSON](summary.json), [generated table](results.md), and [paired-seed deltas](paired_seed_deltas.csv). Invalid pairs have unavailable deltas, not zero degradation.
* [Recording audit](recording_audit.json): all 25 records audited; all required streams present for 24 valid missions; independent recorded-contact counts agree with online counts; nine collection-control inputs match their recorded source hashes.
* [Collection manifest](manifest.json), [analysis manifest](analysis_manifest.json), [exact installed package versions](packages.lock.tsv), [configuration](experiments.json), [mission](mission.json), and [hardware](host_hardware.json). The path/layout plots each have an input-hash manifest alongside them.

Raw generated SDF/YAML, console logs, sampled telemetry and MCAP rosbags remain under `artifacts/comparison_001`. The exported reports are reviewable summaries, not a replacement for that raw archive. The retained source map is `maps/warehouse.yaml`/`warehouse.pgm` with hash registration metadata. Reproduce on Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic using `run_comparison.cmd`, or the suite command in the main README with a new output directory. Gazebo/layout seeds are controlled; bitwise replay and Nav2/AMCL internal RNG seeding are not guaranteed.

Collection hardware was an Intel Core Ultra 7 165H Windows host with approximately 32 GB installed RAM, about 15 GiB visible in WSL, and software OpenGL rendering. No physical robot, paid service or cloud compute was used. An 8 GB minimum, peak resource use and physical-world transfer have not been validated. Wheel slip was not included in this noise/density batch; the subsequent [separate wheel-slip comparison](../wheel_slip/README.md) has its own calibration, baseline, treatment trials and results.
