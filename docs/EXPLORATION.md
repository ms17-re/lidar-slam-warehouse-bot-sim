# Autonomous Exploration with Imitation Learning

The robot chooses **where to go**; Nav2 still plans the path and controls the wheels. SLAM Toolbox builds the map from LiDAR while it moves. This extension integrates those existing algorithms and adds frontier selection, demonstrations, behavior cloning, and a reproducible comparison.

## Architecture

```mermaid
flowchart LR
    G[Gazebo: robot and LiDAR] --> S[SLAM Toolbox]
    S --> M[Observed occupancy grid]
    M --> F[Safe frontier candidates]
    F --> P[Nearest / heuristic teacher / learned scorer]
    P --> N[Nav2 goal and path actions]
    N --> G
    F --> D[Decision dataset]
    D --> T[CPU PyTorch training]
    T --> P
    G --> E[Separate ground-truth evaluator]
    M --> E
```

A frontier is known free space next to unknown space. Connected boundary cells become clusters. Candidate approach poses sit behind each cluster with at least 0.32 m clearance from obstacles **and unknown cells**. An observed-grid search rejects disconnected approaches; Nav2 then checks each path with unknown-space traversal disabled.

All policies share up to eight candidates from the largest eligible frontier clusters. Nearest selects the shortest planned path within this set. The teacher scores estimated unknown area within a 2 m disk, frontier size, path length, turning, and recent failures/visits. The information-gain estimate ignores occlusion; it is a useful heuristic, not a prediction of exact future coverage. Neither policy sees warehouse geometry or simulator poses.

The learned scorer applies the same small MLP to every candidate independently (10 → 32 → 16 → 1). Invalid and padded candidates are masked before cross entropy or selection. Shared weights make scores independent of candidate order; physical target IDs break exact ties consistently. Training-only means and standard deviations normalize inputs. A JSON weight export lets the ROS node use NumPy; training verifies its outputs against PyTorch.

## Frames and modes

`map → odom → base_footprint → base_link → base_scan`

SLAM publishes map-to-odom during exploration. Odometry supplies odom-to-base, and the robot model supplies fixed sensor transforms. Online exploration uses SLAM and Nav2's navigation servers, without AMCL or a preloaded map. The original manual mapping and saved-map/AMCL navigation commands remain available.

Simulator truth is published on `/benchmark/ground_truth`, never into TF or the policy. The evaluation grid uses a fixed, known initial transform: map origin at world (-4, -3, 0). The evaluator checks the initial estimated pose against truth and rejects misaligned episodes; it never fits a transform to improve a score.

## Reproducible workflow

Use the existing **Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic** installation. On Windows, run these inside your Ubuntu-24.04 WSL terminal, from this project directory. CPU software rendering is selected by the runner.

```bash
sudo bash scripts/install_exploration_dependencies.sh system
bash scripts/install_exploration_dependencies.sh learning
bash scripts/build_exploration.sh

# Development smoke test: fresh simulator and logs for each episode.
bash scripts/run_exploration.sh development --policies nearest teacher \
  --output artifacts/exploration_development

# Collect teacher demonstrations on separate layout partitions.
bash scripts/run_exploration.sh train --output artifacts/exploration_train
bash scripts/run_exploration.sh validation --output artifacts/exploration_validation

# Fit on training decisions; validation chooses the checkpoint.
bash scripts/run_exploration.sh fit --train artifacts/exploration_train \
  --validation artifacts/exploration_validation --output artifacts/exploration_model

# Freeze the model/configuration before this comparison.
bash scripts/run_exploration.sh test --policies nearest teacher learned \
  --model artifacts/exploration_model/policy.json --output artifacts/exploration_test

bash scripts/run_exploration.sh analyze artifacts/exploration_test \
  --output results/exploration
```

After dependencies and build, a complete serial study can also run with:
```bash
bash scripts/run_benchmark.sh baseline
bash scripts/run_exploration_study.sh artifacts/my_exploration_study
```
CPU training pins PyTorch 2.16.0 in the project-local virtual environment. Seeds separately control layout generation, Gazebo randomness, and model initialization/minibatch order.

Every output directory must be new. Close manual simulations first. A full campaign launches fresh Gazebo/ROS processes per episode, resets to the same spawn, isolates transport domains, and records configuration, layout/simulation seeds, package versions, source hashes, logs, decisions, outcomes, and a ROS bag. Seeds control layout generation or simulator randomness; they do not make asynchronous physics and ROS scheduling bit-for-bit deterministic. This study does not override or capture every upstream internal RNG state, including Nav2 controller sampling; matched seeds identify controlled inputs rather than identical trajectories.

For an interactive demo after building:
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch warehouse_exploration exploration.launch.py gui:=true rviz:=true \
  policy:=teacher artifact_dir:=artifacts/exploration_interactive
```

## Decisions and safety behavior

A goal is successful when Nav2 returns action status SUCCEEDED. Rejected, aborted, timed out, or canceled goals retain their recorded outcomes. Goal timeout is 40 simulation seconds, with periodic replanning after 30 seconds. Cancellation must receive a terminal action result before a replacement goal is sent. A timeout in ROS communication or stale telemetry invalidates the episode.

Non-floor physical contact starts a collision episode; contacts separated by more than 0.5 simulation seconds count separately. A collision stops exploration. Failed targets remain in memory for 90 seconds and enter a 30 second cooldown; successful targets have an 8 second cooldown. No safe/reachable frontier for 12 seconds after cooldowns expire ends an episode with an explicit reason. That does **not** prove the entire warehouse is mapped. The overall budget is 120 simulation seconds. The conservative grid filter can stop if the current robot cell lacks its clearance margin, even if Nav2 could move away; this is recorded as no_safe_robot_cell.

## Dataset and evaluation

`config/splits.json` separates training (aisles, staggered), validation (alcoves), and test (rooms) by both family and generation seed. Test episodes use three generated room layouts and two simulation seeds per policy. The sealed storage closet is deliberately unreachable. Training records every decision's observed features, candidate mask and teacher label; outcomes join by decision ID. Invalid collection episodes are listed as exclusions rather than silently disappearing.

Coverage uses a fixed 0.1 m world grid, rasterized from simulator box geometry. Free cell centers with 0.25 m robot clearance are split into connected components; only the component containing the spawn is in the denominator. Unreachable rooms are excluded. The circular clearance model is an approximation to the physical footprint, and grid discretization affects connectivity. A reachable cell counts as observed when its fixed map coordinate is classified free in the evolving SLAM grid; unknown, occupied and out-of-grid locations do not count. Coverage accumulates over time. SLAM drift can affect this measurement, which is a limitation of fixed alignment.

The 90% threshold is evaluated at approximately 1 Hz. Analysis scores only samples at or before the 120 second budget; raw endpoints retain cancellation/measurement overrun. Early terminal coverage is held constant to the common budget for plots. Unreached thresholds keep null time/distance and an explicit timeout flag; failures are retained. Short paths from failed episodes are not interpreted as efficiency gains. Policy decisions use no coverage score or ground-truth completion signal. This separates the evaluator's privileged knowledge from deployable behavior.

Results must come from actual closed-loop runs. Offline teacher agreement alone cannot establish exploration quality. Compare the same test layouts, initial poses and budgets across all policies, and report invalid episodes separately. Direct behavior cloning may perform below its teacher; DAgger is a later, bounded experiment only if measured distribution shift justifies it.

Repeated target visits count goals within 0.65 m of an earlier target, including unsuccessful attempts. Physical revisits count re-entry into previously visited 0.5 m truth-grid cells; boundary jitter can affect that raw counter. Decision latency is wall time for candidate generation and Nav2 path queries, with selected-decision statistics separated from empty-frontier polling. Cancellations are broken down by reason in the result summary.

See [demo recording and replay](EXPLORATION_DEMO.md). No-target decisions remain in the records but cannot supply a candidate-classification label; learned target selection shares the classical stopping logic.

## Measured pilot

The original navigation gate passed 5/5 trials before extension. The new study collected six training and two validation teacher rollouts, trained a 897-parameter CPU model on 43 decisions, and completed 18/18 valid held-out test episodes. All reached full reachable-area coverage without collisions. Mean time to 90% was 37.4 s (nearest), 25.3 s (teacher), and 34.7 s (learned). The model matched 10/12 offline validation labels but did not match its teacher's closed-loop efficiency.

[Results, failure analysis and videos](../results/exploration/README.md) · [Measured resume bullets](EXPLORATION_RESUME.md)

The recording/reset audit passed all six matched conditions, and all 25 tests passed. No DAgger or reinforcement-learning result is claimed; the pilot does not isolate a clear distribution-shift failure.

To audit and export a new completed study (use a fresh export directory):
```bash
bash scripts/review_exploration_findings.sh artifacts/my_exploration_study
bash scripts/finalize_exploration.sh artifacts/my_exploration_study \
  "$(cat artifacts/latest_benchmark_session.txt)" results/my_exploration
```

## Official API references

- [Nav2 Jazzy navigation-only launch](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/launch/navigation_launch.py)
- [NavigateToPose action](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/NavigateToPose.action)
- [ComputePathToPose action](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/ComputePathToPose.action)
- [OccupancyGrid message](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/OccupancyGrid.msg)
- [Nav2 controller sampling source](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_mppi_controller/src/noise_generator.cpp)
- [PyTorch cross entropy](https://docs.pytorch.org/docs/2.16/generated/torch.nn.CrossEntropyLoss.html)
- [Supported Jazzy Gazebo pairing](https://gazebosim.org/docs/harmonic/ros_installation/)

Original contributions here are the exploration integration, observable candidate features, dataset partitions, masked scorer, reset/provenance framework and evaluation. SLAM, localization, planning and control remain upstream implementations. The robot and existing asset licenses are documented in [ATTRIBUTION](../ATTRIBUTION.md).
