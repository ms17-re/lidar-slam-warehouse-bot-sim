# Measured exploration and imitation-learning pilot

The learned selector explored successfully, but the heuristic teacher was faster. This comparison uses **three held-out room layouts, two simulation seeds per layout, and three policies**: 18 valid attempts, with no discarded test episodes.

| Policy | 90% reached | Mean time to 90% (sim s) | Mean distance to 90% (m) | Final coverage | Collisions |
|---|---:|---:|---:|---:|---:|
| Nearest frontier | 6/6 | 37.4 | 8.88 | 100% | 0 |
| Information-gain teacher | 6/6 | 25.3 | 7.52 | 100% | 0 |
| Behavior cloning | 6/6 | 34.7 | 8.03 | 100% | 0 |

These are descriptive means from a small pilot. Repeated simulation seeds are not additional independent warehouse geometries. The learned policy did **not** outperform its teacher on mean time or distance to the threshold.

![Coverage versus simulation time](coverage.png)

Thick curves are policy means; thin traces are individual episodes. Scores use recorded samples at or before the common 120 s budget. Early terminal coverage is held constant. Threshold times are sampled at approximately 1 Hz. Null threshold time/distance and timeout flags remain supported in [episode data](episodes.csv), although all test episodes reached 90% here.

| Policy | Mean observed total path (m) | Mean physical grid revisits | Selected-decision latency mean / p95 (ms) | Unsuccessful goals |
|---|---:|---:|---:|---:|
| Nearest | 18.99 | 4.33 | 147.0 / 232.6 | 0 |
| Teacher | 17.00 | 1.50 | 144.9 / 247.8 | 0 |
| Learned | 18.70 | 3.50 | 134.8 / 224.6 | 4 |

All groups had zero repeated target regions. Total paths cover each episode's actual observation window; threshold distances in the first table provide the common-coverage comparison. Latency includes geometry and path queries and varies with candidate count; it is not a neural-inference speed comparison.

## What was learned

The CPU model has **897 parameters** and scores each frontier candidate independently. Training used 43 teacher decisions from six aisle/staggered episodes; 38 had multiple feasible candidates. Two separate alcove layouts provided 12 validation decisions, including 11 with multiple candidates. Layout families and generation seeds are disjoint between training, validation and test.

The selected checkpoint matched 10/12 validation labels (83.3%), or 9/11 decisions with multiple feasible candidates (81.8%). Means and scales were fitted only to feasible training candidates. NumPy deployment matched PyTorch within 1.43e-6, and 120 permutation checks confirmed candidate-order invariance. See [offline audit](offline_audit.json), [training trace](model/training.csv), and [training manifest](model/training_manifest.json).

![Actual training and validation curves](learning.png)

Forty-seven training decisions and seven validation decisions had no feasible candidate label. They remain recorded and listed as exclusions from the classification loss. Unsuccessful navigation outcomes were retained; episodes were not selected for training based on ground-truth coverage.

## Why some goals went badly

The learned rollouts had **four scheduled replanning cancellations**, versus zero in the two classical test groups. All occurred after approximately 30 s of goal execution. Two preceded their episode's 90% threshold and two followed it. Terminal goal accounting is 29 succeeded / 4 canceled for the learned policy, 31 / 0 for the teacher, and 38 / 0 for nearest.

Controller logs in the affected learned runs contain “Failed to make progress.” One canceled goal retained Nav2 error 105, consistent with the upstream [FollowPath definition](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/FollowPath.action). This identifies an execution-progress problem; it does not establish its physical or planning cause.

A retrospective query of the teacher on the learned policy's observed candidates matched **31 of 33 choices**, and matched **all four canceled-goal choices**. Therefore, blaming those cancellations directly on a wrong imitation label would be unsupported. Earlier choices, map evolution, controller recovery and asynchronous execution may all matter; no counterfactual rollout or causal attribution is claimed. The slower mean time despite high decision agreement demonstrates why closed-loop evaluation matters. [Detailed evidence](policy_disagreements.json)

Training also retained two aborted teacher goals with invalid-path code 103; their controller logs reported empty plans. A successful path query at decision time is not a guarantee that a changing-map navigation goal will later complete. Full launch logs and bags remain in the local raw study directory; compact outcomes, decision audits and [controller-log excerpts](failure_log_evidence.json) are included here.

A separate development stop was explained directly by the observed grid: robot-cell clearance was 0.304 m, below the selector's 0.32 m safety margin. The robot had already reached full coverage in that episode. The [development audit](development_decision_audit.json) retains that clearance measurement. This conservative filter can also stop exploration prematurely in harder environments, so `no_safe_robot_cell` is an explicit outcome rather than a declaration that the map is complete.

## Recordings and reproducibility

- [Side-by-side replay: layout 301, seed 33](comparison_layout301_sim33.mp4)
- [Side-by-side replay: layout 301, seed 44](comparison_layout301_sim44.mp4)
- [Final observed-area comparison](observed_maps.png)
- [All metrics and goal-outcome categories](summary.csv)
- [Pairwise comparisons](paired_comparisons.csv)
- [Recording, reset and source audit](recording_audit.json)

The silent videos show recorded map observations, active target stars and true paths at 4x simulation time. Truth geometry is evaluation context, not a policy input. These are telemetry replays, not Gazebo screen captures. The first two complete matched triples were selected in layout/seed order; they are not a selection of only favorable learned runs.

The audit verified identical generated worlds, robots and Nav2 parameters across all six matched conditions, frozen runtime code, required bag topics, and one start/end event per test episode. The original registered robot and warehouse assets still match their hashes. Before this extension, the existing saved-map navigation gate passed all five trials; [gate evidence](navigation_gate.json).

Raw study: `artifacts/exploration_study_001`. This export includes observations, labels, outcomes, coverage telemetry, layouts, parameters, software versions, model weights and provenance. Large ROS bags and full logs stay outside Git.

After building the packages, reproduce the figures or training from this export:
```bash
bash scripts/run_exploration.sh analyze results/exploration/test \
  --output artifacts/exploration_reanalysis
bash scripts/run_exploration.sh fit --train results/exploration/train \
  --validation results/exploration/validation --output artifacts/exploration_retrained
```

## Limits and interpretation

All policies reached the coverage ceiling in these compact, static, long-range-LiDAR worlds. Three related room layouts and one model-training seed do not establish broad generalization. There are only 43 labeled training decisions; the network is a pilot, not a foundation model or a replacement for Nav2.

Coverage is cumulative observed free space on a fixed 0.1 m truth grid, restricted to the spawn's 0.25 m-clearance reachable component. Sealed free rooms are excluded. Fixed initial alignment, SLAM drift, rasterization, circular footprint approximation and map-update timing can affect the score. Physical revisit counts use 0.5 m grid re-entry and can be affected by boundary jitter. Decision latency includes candidate generation and Nav2 path queries, not just neural-network inference.

Layout, Gazebo and training seeds are recorded, but upstream controller RNG state and asynchronous scheduling are not fully controlled. Policy order was fixed within each condition. These results support integration and a reproducible evaluation procedure, not deterministic replay or statistically proven superiority.

No DAgger experiment is reported: the pilot does not isolate a clear distribution-shift failure, and the canceled choices agree with the teacher. Any future aggregation should collect additional training-layout states and preserve the held-out split. No reinforcement learning or physical-robot deployment was performed.

Original work covers warehouse generation, frontier/feature integration, target policies, dataset and training workflow, and evaluation/provenance. SLAM, localization, planning and motor control use upstream packages. [Architecture and commands](../../docs/EXPLORATION.md) · [Asset attribution](../../ATTRIBUTION.md)
