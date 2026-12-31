# Exploration demo

The generated side-by-side MP4s replay **recorded truth trajectories and coverage**. They are labeled telemetry replays, not Gazebo screen captures. The same layout, starting pose, simulator seed and time budget appear in all three panels. An ended episode holds its final pose and coverage; it does not acquire additional observations.

To record the simulator itself, after setup and build:

1. Open two windows for Gazebo and RViz. In a WSL terminal, source ROS and the workspace, then launch a fresh episode:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   LIBGL_ALWAYS_SOFTWARE=1 ros2 launch warehouse_exploration exploration.launch.py \
     family:=rooms layout_seed:=301 seed:=33 policy:=teacher \
     gui:=true rviz:=true artifact_dir:=artifacts/demo_teacher
   ```
2. Record the expanding map, LiDAR, chosen motion and simulation clock with OBS or your desktop recorder. Keep the machine plugged in. No teleoperation or manual goals should run during autonomous exploration.
3. After the episode fully exits, repeat with `policy:=nearest`, then `policy:=learned model:=<absolute-path-to-policy.json>`, and distinct artifact directories. Use identical layout/seed/budget settings. Recording can change scheduling, so these are new demonstrations, not replacements for the archived benchmark.
4. Show the results table and one failure or conservative stop alongside successful exploration. Explain that the model chooses targets while Nav2 controls motion. Credit the upstream robot, SLAM Toolbox and Nav2.

To regenerate the measured comparison videos from an exported dataset:
```bash
bash scripts/run_exploration.sh analyze results/exploration/test \
  --output artifacts/exploration_reanalysis
```

Use 720p capture for a modest laptop. Label any speed changes. Keep the original recordings and their configuration/logs; do not splice successful episodes into a fabricated continuous rollout.
