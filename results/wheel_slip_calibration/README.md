# Recorded wheel-traction validation

These three fresh-world fixed-command probes were measured in Ubuntu 24.04,
ROS 2 Jazzy and Gazebo Harmonic. Each uses seed 11. They verify the treatment
mechanism; they are not repeated delivery missions or a slip-ratio calibration.

| Driven-wheel friction | Truth path (m) | Wheel-odom path (m) | Final displacement disagreement (m) | Truth turn (rad) | Wheel-odom turn (rad) |
|---|---:|---:|---:|---:|---:|
| Nominal (1.0) | 1.422 | 1.400 | 0.006 | 1.594 | 1.600 |
| 0.05 | 1.369 | 1.400 | 0.059 | 0.632 | 1.600 |
| 0.01 | 0.847 | 1.400 | 0.553 | 0.137 | 1.600 |

All probes had zero detected obstacle contacts and passed telemetry/reset checks.
Path length includes small simulated chassis jitter; nominal truth path being
slightly longer than odometry is not a claim of negative tire slip. The figure
shows start-relative displacement and unwrapped heading over common timestamps.

![Measured traction checks](calibration.png)

See [exact values](calibration.csv) and [input hashes](manifest.json). Raw data,
generated robot/world/configuration and logs remain in
`artifacts/slip_probe_nominal_001`, `artifacts/slip_probe_mu005_001` and
`artifacts/slip_probe_mu001_001`. The package snapshot was captured after these
probes during the same session; each probe did not independently snapshot apt.
No package installations occurred between probes and the snapshot.

Reproduce with [the calibration commands](../../docs/WHEEL_SLIP.md), then:

```bash
python3 scripts/plot_slip_calibration.py --output results/calibration_NEW \
  artifacts/probe_nominal_NEW artifacts/probe_mu005_NEW artifacts/probe_mu001_NEW
```

The low-traction setting demonstrably changes simulated physical motion while
wheel odometry continues to integrate wheel rotation. The full delivery suite
tests the combined response of AMCL and Nav2 to that mismatch. Neither the
friction coefficient nor these discrepancies are percentages of wheel slip.
