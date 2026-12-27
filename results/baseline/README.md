# Measured preliminary baseline

Five fixed-seed missions from `artifacts/baseline_002`, collected on 2026-12-26 after configuration stabilization. All five are valid, complete all four delivery goals, and record zero collision episodes. All sampled truth poses have timestamp-matched localization estimates.

| Measurement | Observed result |
|---|---:|
| Mission success | 5 / 5 (100%) |
| Success Wilson 95% interval | 56.6%–100% |
| Collision episodes, total | 0 |
| Mean mission travel time | 72.665 simulation s |
| Mean actual path length | 28.607 m |
| Mean per-trial position RMSE | 0.102 m |
| Mean per-trial heading RMSE | 0.019 rad |

These are actual run results, not example values. Time/path means include successful missions; all five succeeded here. Localization errors use the registered fixed map/world alignment and simulator truth exclusively for evaluation. This small sample does not establish a universal success guarantee.

See [trial records](trials.csv), [summary](summary.json), [metric plots](comparison.png), [truth paths](truth_paths.png), [run manifest](manifest.json) and [analysis manifest](analysis_manifest.json). Raw logs, effective parameters, telemetry and rosbags remain in the source artifact directory. Hardware: Intel Core Ultra 7 165H host with approximately 32 GB installed RAM; WSL sees about 15 GiB RAM. Rendering used Mesa software OpenGL. This does not verify an 8 GB minimum system requirement.

`completeness.json` correctly flags 20 missing degraded trials because this was intentionally a baseline-only run against the full experiment configuration. Do not present this directory as a completed degradation comparison or pool it with another run. The separate full comparison reruns its own baseline gate.

An earlier `artifacts/baseline_001` attempt is retained separately: two valid failed trials and one interrupted trial, exposing an acknowledgement timeout and a strict heading-tolerance boundary. Those failures informed the documented Nav2 configuration changes and are not silently removed from this run.
