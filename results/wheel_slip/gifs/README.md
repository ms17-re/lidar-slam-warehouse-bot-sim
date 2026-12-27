# Recorded benchmark GIFs

These animations replay actual recorded telemetry. They are not Gazebo or RViz
screen recordings, and no new missions were simulated to make them.

* [Side-by-side mission replay](wheel_slip_missions.gif): seed 22, nominal
  traction versus wheel friction 0.05 and 0.01. The same seed has valid data
  in all three conditions and illustrates a collision. Playback is 8x; all
  panels use elapsed time from their first recorded mission sample. Ended
  missions hold their final recorded pose and show the terminal outcome.
  Blue is simulator truth; dashed orange is the localization estimate. The
  blue arrow indicates actual heading, and black crosses mark delivery goals.
  This is an illustrative trial, not an aggregate of all seeds.
* [Traction calibration](wheel_slip_calibration.gif): three actual seed-11
  probes receiving the same fixed acceleration pulses and turn command.
  Solid lines show simulator motion; dashed black is nominal wheel odometry
  as a reference. Playback is 1x. These are diagnostics, not delivery missions.

Both GIFs loop and hold the final result for two seconds. See
[input and output hashes](gif_manifest.json) and the
[full measured comparison](../README.md).

Reproduce from the project folder in Ubuntu with the project overlay sourced:

```bash
python3 scripts/make_benchmark_gifs.py \
  --dataset artifacts/wheel_slip_001 --output results/gifs_NEW --seed 22 \
  --calibration artifacts/slip_probe_nominal_001 \
    artifacts/slip_probe_mu005_001 artifacts/slip_probe_mu001_001
```

Use a new output directory. The script requires real, valid telemetry for the
selected seed in every condition and preserves the source data.
