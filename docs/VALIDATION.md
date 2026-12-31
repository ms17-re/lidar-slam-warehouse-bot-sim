# Validation record

## Current outcome — 2026-12-26

The controlled comparison is complete: **25 attempted trials, 24 valid successful missions and one invalid startup**. All valid missions completed all four delivery goals with zero detected collision episodes and 100% timestamp-matched localization coverage. The full recording audit passed. See [results/comparison](../results/comparison/README.md) for actual tables, plots, uncertainty, the invalid case and provenance.

The separate [physical wheel-slip batch](../results/wheel_slip/README.md) is also complete: 15 attempts, five nominal successes, nine valid degraded failures and one invalid startup. All 14 valid missions had complete timestamp-matched localization coverage. Friction 0.01 produced two collision episodes; offline rosbag contact recounts agreed with the online detector. Both the recording audit and the audit of actual generated treatment files passed for all 15 records. Three preceding fixed-command probes verified wheel-odometry/truth divergence under reduced driven-wheel friction.

This validates the software mapping/navigation integration and the measured noise/density and wheel-slip benchmarks. Explicit paused-clock/bridge-loss watchdog injections, resumable mapping restoration and peak-resource/real-time-factor profiling remain unvalidated. Physical robot validation is outside this software-only project's scope.

Wheel-slip failure evidence includes a Nav2 abort, a post-success estimated heading outside 0.25 rad, and collision-triggered cancellation. Eight goals reported succeeded by the predefined estimated-pose rule were outside the same limits against truth; [goal_endpoints.csv](../results/wheel_slip/goal_endpoints.csv) makes that distinction explicit. The friction-0.05/seed-11 invalid startup sent no goals: navigation bringup did not reach the navigator's active lifecycle state before the deadline. Its log stops progressing during navigation configuration; the root cause remains unresolved. It is not attributed to traction, retried or counted as a valid navigation failure.

## Host, stack and repository scope

The initial workspace inspection on 2026-12-25 found an empty target project folder and no applicable AGENTS.md in its ancestry or subtree. Project source and artifact writes stayed within this folder; no sibling robotics project was changed.

The Windows host reports NT 10.0.26300. An older WSL2 distribution named `Ubuntu` reports Ubuntu 26.04.1; it was left unchanged except for starting it to run the initial portable checks. The user installed a separate `Ubuntu-24.04`, reporting Ubuntu 24.04.5. The official ROS apt-source package (1.3.0~noble) and project dependencies were installed there. ROS 2 Jazzy / Gazebo Harmonic is the officially documented supported pairing; installed Gazebo reports **8.16.0**. The ROS web installation page was access-blocked, so its official GitHub documentation source was inspected for repository setup.

`colcon build --base-paths src --packages-select warehouse_benchmark --symlink-install` passed. ROS imports, installed robot interfaces and launch arguments were checked. Exact package versions are archived in each run's `packages.lock.tsv`. The workspace remains in the original project folder on `/mnt/c`.

The host has an Intel Core Ultra 7 165H, approximately 32 GB installed RAM and Intel Arc graphics; WSL sees about 15 GiB RAM. Default OpenGL is Mesa llvmpipe. Forcing D3D12 reported acceleration in `glxinfo`, but Gazebo then failed with device removal/GLX errors. **`LIBGL_ALWAYS_SOFTWARE=1` is the validated rendering path.** No Windows driver or persistent graphics setting was changed. An 8 GB minimum and wall-time performance are not established by these runs.

## Baseline integration evidence

* `artifacts/official_baseline_001`: accelerated simulator startup failed; logs and failure result are retained.
* `artifacts/official_baseline_002`: exposed a probe startup-order error and was interrupted; no completed result JSON was produced.
* `artifacts/official_baseline_003/probe.json`: passed a short live goal using the unmodified official Nav2 robot/world/configuration with software rendering. Scans, odometry and localization were observed, and the action returned SUCCEEDED. RViz/component-container errors during official-example teardown remain in its log.
* The runner now waits for AMCL, sends the fixed known starting-pose prior, checks localization, and only then waits for BT navigator readiness. This avoids waiting for Nav2 while its global costmap waits for map TF. Interrupted cleanup uses `rclpy.try_shutdown()`.
* `artifacts/warehouse_mapping_smoke_001`: LiDAR, truth, SLAM map and TF worked, but contacts were missing. Harmonic's Contact system needs the topic inside `<contact>`; that placement was corrected and covered by a unit assertion. Physical floor support supplies contact-stream activity; Harmonic does not send an empty message every update.
* `artifacts/warehouse_mapping_smoke_002/probe.json`: passed with live scan/truth/contact/map streams, the expected TF chain, zero non-floor contacts and clean process shutdown. Truth remained on its separate evaluation topic near world `(-4,-3)`.
* The user confirmed robot motion, LiDAR/map display updates, and later successful manual navigation to a short goal and all four delivery areas. RobotModel needed enabling in the default navigation RViz view. These manual observations are functional evidence, not benchmark metrics.

## User map and battery-loss recovery

A user mapping session ended when the laptop battery ran out. No saved map existed then; configuration/logs could not restore the lost SLAM state. The launcher was changed to create a new timestamped session automatically while preserving earlier files. A manual occupancy-grid checkpoint helper was added; it does not claim resumable SLAM state.

The user completed mapping in `artifacts/mapping_20261226T083859Z_3mBPfS`. With SLAM still running, map_saver_cli reported **Map saved successfully**, writing `maps/warehouse.pgm` and YAML: 200 × 159 cells at 0.05 m/cell, grid origin `[-1.024,-0.983,0]`.

`scripts/inspect_map.py` plotted those actual bytes against the fixed world/map alignment without fitting a new transform. Shelves/walls aligned, no global rotation or obvious doubled geometry was apparent, and all four goal centers were free with nearest occupied cells more than 0.89 m away. The map/image and nominal world/robot hashes were registered in `warehouse.yaml.metadata.json`. These geometry diagnostics are not localization accuracy measurements.

The live `/slam_toolbox/serialize_map` service returned success and wrote nonempty `warehouse.posegraph` and `warehouse.data` backups. Deserialization/restored mapping has not been tested. AMCL navigation uses the frozen occupancy map, not that graph.

## Evaluator checks before measurement

`scripts/validate_evaluator.py` explicitly marks its outputs `benchmark_results=false` and uses disposable fresh worlds:

* `artifacts/evaluator_contact_001/validation.json`: passed. Three stationary simulation seconds produced zero collision episodes from floor support. A fixed timed turn and slow open-loop wall drive produced one non-floor collision episode; the robot was stopped. Truth assessed reset/outcome only and never steered the drive.
* `artifacts/evaluator_timeout_001/validation.json`: passed. A fresh world reset the robot after wall contact. A diagnostic 0.25-second goal deadline produced `timeout` with terminal Nav2 status 5 (CANCELED). The benchmark's per-goal deadline stayed 120 simulation seconds.

## Recorded results and retained failures

`artifacts/baseline_001` was interrupted after two valid failures and a third in-progress attempt. Seed 11 hit the internal `follow_path` acknowledgement deadline. Seed 22 returned Nav2 success but its final estimated heading error was about 0.2508 rad, outside the unchanged 0.25 rad benchmark limit. Those remain failures.

Before subsequent collection, the Nav2 configuration was stabilized with 1000 ms BT acknowledgement/cancellation deadlines, MPPI visualization disabled and stopping targets of 0.20 m/0.20 rad. Benchmark acceptance stayed 0.25 m/0.25 rad and 120 simulation seconds per goal. Hidden action-status recording was explicitly enabled after the first attempt's bag warning. These are upstream configuration changes, not newly implemented navigation algorithms.

The preliminary `artifacts/baseline_002` passed all five seeds with complete coverage and zero detected collisions. Its selected exports in `results/baseline` remain separate from the full comparison.

The independent `artifacts/comparison_001` passed its own five-seed baseline gate, then attempted all 25 configured trials. **Twenty-four valid missions succeeded; one 5 cm/seed-11 startup was invalid.** The runner could not confirm BT navigator readiness within its deadline, although the server log showed activation. It sent no goals in that attempt. The discrepancy remains unresolved and is not established as a noise effect. No invalid attempt was retried or replaced.

The report distinguishes 4/4 valid navigation successes from 4/5 attempted completions in that group; other groups are 5/5. Invalid data never becomes zero localization error. Mean mission time was 73.239 simulation seconds for baseline versus 80.015 with six crates. The [full report](../results/comparison/README.md) contains all six requested measurements, paired-seed deltas and small-sample uncertainty.

The full recording audit passed for all 25 records. Required streams were present for every valid mission; independent contact recounting using recorded sensor timestamps agreed with online counts; nine selected simulation/runner control inputs matched collection-time hashes. Invalid attempts remain explicit without a claimed navigation-performance audit. Postprocessing has separate source/input-hash manifests. Figures were generated from actual recorded files and visually inspected. Simulator and recorder processes were stopped after the batch.

## Verification and remaining work

**Thirteen unit tests passed**, covering geometry, heading wrapping, truth path length, missing-TF accounting, collision debounce, seeded/nested layouts, instrumentation, goal clearance, valid/attempted denominators, missing-result completeness, invalid paired comparisons and isolated wheel-friction changes with invalid-value rejection. Syntax/configuration checks parsed **24 Python files**, package XML, JSON and YAML/RViz configuration. Shell launcher syntax checks passed. Scientific plotting, treatment-audit, recording-audit and report-export helpers ran on actual data. Two recorded-telemetry GIFs were rendered and checked for changing frames, timing, readable final outcomes and matching output hashes; these are data replays rather than simulator screen recordings.

- [x] Build and official baseline goal on the pinned stack.
- [x] One-command warehouse mapping, live sensor/TF checks and user visual confirmation.
- [x] Save, inspect, align and register the actual reference map.
- [x] Saved-map AMCL/Nav2 navigation and the manual four-location route.
- [x] Floor-negative/wall-positive contact detection and timeout cancellation.
- [x] Fresh-world reset and repeated recorded baseline missions.
- [x] Fixed-map noise/density comparisons with seeded nested obstacles.
- [x] Actual tables, plots, trajectory/layout figures, recording audit and provenance.
- [ ] Explicit paused-clock and bridge-loss watchdog fault checks.
- [ ] Pose-graph restoration/resumed mapping.
- [ ] Peak resource use and real-time-factor profiling; no minimum-RAM claim.
- [x] Physically verified simulated wheel-slip calibration and experiments.

Gazebo/layout seeds are controlled; AMCL/Nav2 internal RNG streams and thread scheduling are not explicitly seeded. Bitwise replay across hardware is not promised. Physical-world transfer is not claimed.

## Autonomous exploration extension

The existing saved-map navigation gate was run before implementation: 5/5 valid successes. The exploration study then collected six teacher training episodes and two validation episodes, trained the CPU scorer on 43 labeled decisions, and ran three policies on three held-out layouts with two seeds each: 18/18 valid test episodes.

All reached full reachable-area coverage with zero collisions. The learned policy had four scheduled replanning cancellations. Time/distance and failure interpretation are reported in the [measured findings](../results/exploration/README.md).

Final checks passed: 13 original regression tests, 10 exploration/coverage tests, two PyTorch masking tests, 120 actual-model permutation checks, exported-inference parity, required recording topics and episode events, and identical generated assets across all six matched conditions. The original registered world/robot hashes and frozen runtime source hashes also passed. [Audit evidence](../results/exploration/recording_audit.json)