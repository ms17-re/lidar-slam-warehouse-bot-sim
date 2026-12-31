# Warehouse Robot Mapping and Navigation Benchmark

A ROS 2 benchmark studying how sensor noise, new obstacles, and wheel slip affect warehouse navigation. A Python framework repeats four-stop delivery missions and compares reported outcomes with simulator ground truth.

[Experiment protocol](docs/PROTOCOL.md) · [Setup](docs/SETUP.md)

![Recorded nominal and low-traction missions](results/wheel_slip/gifs/wheel_slip_missions.gif)

*Recorded seed-22 missions at 8x speed. Blue: true path. Dashed orange: estimated path. Ended missions hold their final pose.*

## How it works

**SLAM Toolbox** builds a map from LiDAR and wheel odometry. During navigation, the map stays fixed: **AMCL** estimates location, and **Nav2** plans and controls motion. Gazebo supplies physics and sensors; RViz displays the robot's estimated view.

```mermaid
flowchart LR
  G[Gazebo robot and LiDAR] --> L[AMCL localization]
  M[Saved SLAM map] --> L
  M --> N[Nav2 planning and control]
  L --> N
  R[Python mission runner] -->|Goals| N
  N -->|Velocity commands| G
  G -->|Truth and contacts| E[Evaluation]
  L -->|Estimated pose| E
  N -->|Outcomes| E
```

Ground truth is evaluation-only. The frame chain is `map -> odom -> base_footprint -> base_link -> base_scan`: wheel odometry tracks motion, while localization corrects drift.

## Autonomous exploration with imitation learning

An extension replaces fixed delivery goals with **frontier selection**: the robot chooses safe boundaries between observed free space and unknown space. Nearest-frontier and information-gain heuristics provide classical baselines; a small CPU-trained model learns to score the same candidates from teacher demonstrations. Nav2 handles planning and control throughout.

Training, validation and test partitions separate warehouse families and layout-generation seeds. A separate evaluator measures reachable-area coverage using simulator truth; the policies receive only observed maps, estimated state and action outcomes.

Exploration runs SLAM online while Nav2 plans and controls motion. The 897-parameter CPU model was trained on 43 teacher decisions. On three held-out layouts and two seeds per policy:

| Selector | Mean time to 90% coverage |
|---|---:|
| Nearest frontier | 37.4 sim s |
| Information-gain teacher | 25.3 sim s |
| Behavior cloning | 34.7 sim s |

All 18 episodes reached full reachable-area coverage without collisions. The learned policy had four replanning cancellations and was slower than its teacher. This is a small simulation pilot, not evidence of general superiority.

**Layout 301, simulation seed 33**

![Nearest, teacher and learned exploration: layout 301, seed 33](results/exploration/gifs/exploration_layout301_sim33.gif)

**Layout 301, simulation seed 44**

![Nearest, teacher and learned exploration: layout 301, seed 44](results/exploration/gifs/exploration_layout301_sim44.gif)

*Recorded map/trajectory replays at 4x simulation time. Left to right: nearest, teacher, learned. Stars mark active targets. These are telemetry replays, not Gazebo screen recordings.*

[Architecture and workflows](docs/EXPLORATION.md) · [Measured findings and videos](results/exploration/README.md)


## What the experiments revealed

**More obstacles increased delivery time.** All 24 valid noise/density missions completed without collisions; one of 25 attempts was an invalid startup. Six crates, absent from the saved map, increased mean route time from **73.239 to 80.015 simulation seconds (+9.3%)** and path length by **0.350 m**. Increased LiDAR noise caused no navigation failure in these valid runs.

**Low traction exposed localization and navigation failures.** A separate batch used a fresh baseline and the same five seeds per condition:

| Wheel friction | Completed / valid missions | Collisions | Position RMSE (m) | Heading RMSE (rad) |
|---|---:|---:|---:|---:|
| Nominal | 5 / 5 | 0 | 0.099 | 0.016 |
| 0.05 | 0 / 4 | 0 | 1.156 | 1.205 |
| 0.01 | 0 / 5 | 2 | 0.931 | 0.717 |

One additional 0.05 attempt was an invalid startup. Failed missions have unequal observation windows; lower RMSE at 0.01 does not indicate better localization. Neither degraded group completed a route.

**Reported completion can disagree with reality.** Eight degraded goals passed estimated-pose acceptance while missing the same tolerance against truth. Calibration confirmed wheel rotation without equivalent chassis motion. Pose divergence and repeated “Failed to make progress” logs support an odometry/localization mismatch explanation; exact component contributions and startup causes remain unresolved.

[Experiment results](results/README.md) · [Traction calibration](results/wheel_slip_calibration/README.md) · [Endpoint audit](results/wheel_slip/goal_endpoints.csv)

## Reproducing the benchmark

The stack is **Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic**. After [setup](docs/SETUP.md), run from the project root:

```bash
bash scripts/run_benchmark.sh baseline
bash scripts/run_benchmark.sh compare
bash scripts/run_benchmark.sh slip
```

Each trial uses simulation time, identical mission/seed sets and a fresh world/ROS stack. Results retain configurations, versions, logs and recordings, measuring completion, collisions, time, actual travel and localization error separately.

See the [run guide](docs/RUNNING.md) for mapping/navigation and the [protocol](docs/PROTOCOL.md) for scoring. Raw `artifacts/` recordings are excluded from Git; exported results and GIFs are included.

## Scope

Custom work covers the warehouse, integration, fault injection, frontier selection, behavior cloning and evaluation framework. SLAM, AMCL and navigation algorithms come from [upstream packages](ATTRIBUTION.md).

Five trials per condition and simplified physics limit generalization. Physical-robot performance is untested. [Validation](docs/VALIDATION.md)
