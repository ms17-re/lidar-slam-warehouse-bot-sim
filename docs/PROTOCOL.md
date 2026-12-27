# Measurement and trial protocol

## Modes and initial conditions

Mapping uses SLAM Toolbox only and nominal 0.01 m LiDAR noise with no added crates. Freeze one occupancy map after complete coverage. Register its bytes and verify map origin world `[-4,-3,0]`. Navigation uses Nav2 map_server + AMCL + Nav2 servers and never updates the reference map. Only estimated TF, scans, wheel odometry and map enter the navigation stack.

The automatic runner supplies the configured initial map pose `[0,0,0]` with covariance 0.04 m² in X/Y and 0.04 rad² in yaw. This is an identical known-spawn prior each trial, not a kidnapped-robot or global-localization test. Gazebo truth cannot change goals, localization, costmaps, planner inputs or controller commands. Evaluation can terminate a trial after a detected collision or invalid telemetry, but never steer it.

One trial is the full ordered receiving→packing→dispatch→home mission. Later goals start where the previous goal ended. On the first goal failure, cancel and terminate the mission; later goals are not attempted. The next trial always starts fresh.

## Explicit outcome definitions

* **Goal success:** Nav2 `NavigateToPose` returns action status SUCCEEDED (4), and the final estimated map pose is within 0.25 m and 0.25 rad of the requested goal. This definition uses localization estimates, not ground truth. Endpoint truth agreement is assessed through the separate localization measurements.
* **Mission success:** all four goals succeed, in order, with zero detected collision episodes. Trial validity and localization coverage are reported separately.
* **Collision:** a contact from any instrumented robot link with a non-floor object. Simultaneous contacts aggregate into one episode; a new episode requires more than 0.5 simulation seconds since the previous contact. Ground-plane support contacts are excluded by scoped model name. No proximity threshold or LiDAR hit substitutes for contact. The first episode aborts this mission, so a collision-free success benchmark normally has zero or one episode per trial. Positive/negative contact tests must validate model names and bridge heartbeats before trusting the counter.
* **Timeout:** 120 simulation seconds after acceptance of an individual goal. Cancel the action and wait for the terminal response. Failure to confirm cancellation within bounded wall-time waits invalidates the trial, and the orchestrator destroys the complete session.
* **Infrastructure failure:** no action server or `/clock` in 90 wall seconds; AMCL or BT navigator not active within 60 seconds each; missing initial TF/truth/contact heartbeat in a further 60 seconds; telemetry lost for over 2 wall seconds or truth over 0.5 simulation seconds stale; clock stall over 10 wall seconds; backward clock jump; per-goal wall watchdog over 600 seconds; or outer mission watchdog over 3000 seconds. Store an invalid result or an `infrastructure_error.json`. Infrastructure failures do not silently count as navigation success or disappear from attempted-trial totals.

## Reset and isolation

Every trial launches an entirely new Gazebo world and new robot, bridge, robot_state_publisher, map server, AMCL and Nav2 stack. There is no within-trial reset service and no retained AMCL particles, costmap, planner recovery state, clock or wheel odometry. After the mission, stop the runner, flush/stop rosbag, then stop launch and all children, escalating process-group signals if necessary. Do not run other simulations in the selected ROS domain. Each trial has a unique Gazebo transport partition and the suite uses a configurable dedicated ROS domain (default 86). Do not run concurrent suites sharing a domain.

The world is unpaused from startup, robot spawns at world `(-4,-3,0.01 z,0 yaw)`, crates are static, and no motion command is sent until the fixed localization prior is supplied and evaluation streams are ready. Startup settling is outside mission time. Confirm the first repeated baseline trials have consistent resting poses and no stale processes. Gazebo global RNG is seeded; multithreaded execution is not guaranteed deterministic.

## Metrics and denominators

Before measured trials, use disposable adapter checks (with any manual Gazebo/Nav2 session stopped):

```bash
export LIBGL_ALWAYS_SOFTWARE=1 # validated on the current WSL host
python3 scripts/validate_evaluator.py --phase contact --output artifacts/contact_check_NEW
python3 scripts/validate_evaluator.py --phase timeout --output artifacts/timeout_check_NEW
```

Both require the project overlay to be sourced and new output directories. They test actual floor/obstacle contacts, a fresh-world reset and confirmed timeout cancellation; the contact test deliberately touches a simulated wall at low speed. Their output is diagnostic and must not be pooled into delivery-mission results. The timeout test changes only its diagnostic mission copy to a 0.25-second deadline.

* Navigation success rate = successful valid missions / valid missions. Export attempted, valid and invalid counts and a Wilson 95% interval. Also export end-to-end success = successful valid missions / all attempted trials, so invalid startups remain visible as non-completions in a separate rate. Never present an incomplete run as the full comparison.
* Collision count = episode onsets during the active mission. Failed missions retain their collision count.
* Travel time = simulation seconds from mission start to final outcome. Per-goal elapsed seconds are also stored. Failed-trial durations are partial attempts, not comparable completed delivery times.
* Actual path length = sum of XY distances between ground-truth model poses sampled at roughly 10 Hz during the active mission. The model reference is `base_footprint`; this measures simulated motion rather than odometry-integrated or planned distance. It slightly underestimates curved motion between samples and can include physics jitter.
* Localization position RMSE = square root of mean squared XY distance between estimated map→base_footprint and world truth converted using the fixed registered alignment. Heading RMSE uses yaw differences wrapped into `[-pi,pi]`. Truth messages wait 0.2 simulation seconds for TF, and TF is queried at their timestamps, with no latest-transform fallback.
* Localization coverage = timestamp-matched estimated poses / sampled truth poses. RMSE is marked unsuitable for comparisons below 95% coverage or fewer than 10 matched samples. Missing estimates never become zero error. Coverage does not remove an otherwise valid navigation outcome from the success-rate denominator. Very short failures such as goal rejection remain navigation failures even if there are too few samples to report path/RMSE; path requires at least two poses. Truth sampling gaps over 0.5 simulation seconds invalidate instrumentation.

`trials.csv` retains partial failed-mission time/path. The summary and plots compare time/path **only among successful missions**, and localization metrics only where localization coverage is valid. Report this survivor selection whenever presenting time/path, alongside success rate; lower successful-trial time alone is not evidence of better robustness. Other means include all applicable valid trials. Raw telemetry permits further paired-seed analysis. Treat five trials as exploratory; increase trials before stronger claims.

`paired_seed_deltas.csv` and JSON compare each condition to the baseline with the identical seed. An invalid pair has unavailable deltas, not zero degradation. Time/path differences require both missions to succeed; localization differences require adequate coverage on both sides. The trial table retains invalid attempts. `analysis_manifest.json` records the actual postprocessing code, software versions and input-file hashes separately from the collection manifest, allowing analysis updates without implying that simulation parameters changed during a batch. The trajectory figure has its own input-hash manifest.

The only controlled change for noise treatments is LiDAR Gaussian range noise standard deviation, with the same sensor rate/limits/robot geometry. Density treatments select 3/6 nested seeded crate slots with small seeded position jitter. Crates were absent in the reference map, so this measures robustness to environmental changes as well as local obstacle avoidance. The fixed shelves, spawn, mission, software, map and nominal sensor noise remain fixed. That original comparison includes no slip treatment. The separate [wheel-slip comparison](WHEEL_SLIP.md) changes only driven-wheel friction, uses nominal LiDAR and zero added crates, and repeats its own baseline with the same five seeds.

## Configuration stabilization before comparison

An exploratory recorded attempt (`artifacts/baseline_001`) exposed two integration failures: Nav2 aborted a first goal when its 20 ms internal `follow_path` acknowledgement deadline expired, and another trial ended with an estimated heading error of about 0.2508 rad after Nav2 had reported success. Both remain failures under the original acceptance rule; an in-progress third seed was interrupted during investigation. That incomplete attempt must not be combined with later runs.

The stabilized launch configuration sets BT acknowledgement/cancellation timeouts to 1000 ms, disables MPPI trajectory visualization, and uses Nav2 stopping tolerances of 0.20 m/0.20 rad. Benchmark success limits remain 0.25 m/0.25 rad and each goal still has 120 simulation seconds. These are upstream Nav2 configuration changes, not new planning/control algorithms. Their purpose is to leave stopping margin and tolerate scheduling latency on the recorded CPU-rendered laptop. The timeout units follow the [official Jazzy BT Navigator documentation](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/).

The first attempt's rosbag warning also revealed that the hidden Nav2 action-status topic was not captured. Outcomes were retained in JSON, and subsequent recordings explicitly include hidden topics. Effective YAML, code hashes and package versions distinguish each run; do not compare conditions collected with different configurations as a controlled degradation experiment.
