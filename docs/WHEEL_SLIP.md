# Physical traction experiments

This extension follows the measured baseline and noise/density batch. It is a
separate comparison with its own five-seed nominal control. It does not pool
earlier baseline measurements with the new treatments.

The independent variable is driven-wheel Coulomb friction: upstream nominal
`mu = mu2 = 1`, then 0.05 and 0.01 on both wheels. These deliberately severe,
dimensionless simulator coefficients are not percentages of slip or calibrated
real floor materials. The simulator computes the resulting motion. There is no
command scaling or injected odometry offset. Geometry, mass, joint controller,
wheel radius, upstream slip compliance, LiDAR noise, map and mission stay fixed.
No crates are added, so the environment geometry matches the saved map.

Gazebo Harmonic uses gz-physics 7's DART backend here. Its
[SDF collision loader](https://github.com/gazebosim/gz-physics/blob/gz-physics7/dartsim/src/SDFFeatures.cc)
loads `surface/friction/ode/mu` and `mu2` into the DART friction coefficients.
Despite the XML tag's name, these parameters are used by this DART backend.
This project uses that mechanism, not the optional Gazebo WheelSlip system.
The nominal generated robot bytes still have to match the registered mapping
robot hash before the suite can run.

## Calibration before delivery trials

In Ubuntu, from this folder with ROS and the project overlay sourced:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
python3 scripts/calibrate_slip.py --friction nominal --output artifacts/probe_nominal_NEW
python3 scripts/calibrate_slip.py --friction 0.05 --output artifacts/probe_mu005_NEW
python3 scripts/calibrate_slip.py --friction 0.01 --output artifacts/probe_mu001_NEW
```

Each command starts a fresh world. Four fixed straight acceleration pulses
(0.35 m/s for one simulation second, then zero for one second) precede a fixed
0.8 rad/s turn for two seconds and two seconds of settling. Ground truth never
steers the probe; it records reset, motion and contact safety. An obstacle
contact or stale stream invalidates the probe. This is a diagnostic trajectory,
not a delivery mission or a success-rate sample.

`probe.csv` records truth and timestamp-interpolated wheel odometry. Displacement
is compared relative to each stream's starting position, and unwrapped heading
changes are compared over the same time interval. The probe measures the
odometry/motion discrepancy; it does not estimate an instantaneous tire slip
ratio. It retains generated assets, logs, command schedule and script hash.

## Reproduce the mission comparison

Close other simulation/teleoperation sessions and keep the laptop plugged in.
Build the package after updating it. From Windows run `run_wheel_slip.cmd`, or:

```bash
bash scripts/run_benchmark.sh slip
```

This runs 15 attempted missions: three conditions, each with seeds
11, 22, 33, 44, 55 and the identical ordered four-goal mission. All five fresh
baseline trials must pass the existing stability gate before low traction runs.
Each trial restarts Gazebo and ROS, initializes AMCL from the same known spawn,
and records generated coefficients, package versions, hashes, logs, rosbag,
outcomes and truth telemetry. The existing success, collision, timeout, reset
and localization rules in [PROTOCOL.md](PROTOCOL.md) apply unchanged.

Wheel odometry estimates motion from wheel rotation; during physical slip it
can disagree with the chassis motion. AMCL can correct the map-to-odom estimate
using LiDAR, so visible slip does not guarantee localization failure. Report
localization RMSE separately from delivery success, including partial failed
missions and the successful-only selection for time/path means. Small samples,
global symmetric low traction, simplified rigid contacts and an unloaded robot
limit generalization. There is no physical-robot validation.

## Analyze and audit recorded output

The launcher prints the new run directory and records it in
`artifacts/latest_benchmark_session.txt`. For the first recorded comparison:

```bash
ros2 run warehouse_benchmark analyze artifacts/wheel_slip_001
python3 scripts/plot_paths.py artifacts/wheel_slip_001
python3 scripts/audit_slip_treatments.py artifacts/wheel_slip_001
python3 scripts/audit_recordings.py artifacts/wheel_slip_001
python3 scripts/export_slip_report.py artifacts/wheel_slip_001 --output results/wheel_slip
```

Substitute the actual run directory for subsequent batches and use a new export
directory. Export requires all configured trial results and passing recording
and treatment audits. The treatment audit compares actual generated robot XML,
world, Nav2 and bridge files. An audit against current collection source is
expected to fail after relevant source changes; retain the audit and manifests
from the original collection instead of implying that later code was used.

## Show a single degraded run in Gazebo and RViz

After the automated batch has stopped, source ROS and the project overlay in
Ubuntu and run from the project folder:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch warehouse_benchmark warehouse.launch.py mode:=navigation \
  map:="$PWD/maps/warehouse.yaml" wheel_friction:=0.05
```

Use the saved-map initialization steps in the main README: enable RobotModel
in RViz, initialize the known starting pose with **2D Pose Estimate**, and wait
for localization and navigation to show active. Then send a nearby clear goal.
The wheels may rotate faster than the chassis turns; compare that behavior to
the recorded calibration plot. This manual demonstration is separate from
automated benchmark data. Stop it with Ctrl+C before starting another suite.
