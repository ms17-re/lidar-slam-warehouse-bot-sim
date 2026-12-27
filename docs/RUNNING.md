# Mapping and navigation

Complete [setup](SETUP.md) first. From the project root, source ROS and the built
workspace in each Ubuntu terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Software rendering is the validated graphics path on the tested WSL host.
The registered reference map is already included; creating another map is optional.

## Mapping

```bash
bash scripts/start_mapping.sh
```

This starts Gazebo, the robot, LiDAR, SLAM Toolbox and RViz in a fresh session.
In a second sourced terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p use_sim_time:=true -p speed:=0.15 -p turn:=0.5
```

Focus that terminal: `i` drives forward, `j`/`l` turn and `k` stops. Drive through
the aisles and delivery areas. Save optional occupancy-grid checkpoints with
`bash scripts/save_map_checkpoint.sh` while mapping remains active.

To save a separate reference without overwriting the supplied map:

```bash
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/warehouse_new" \
  --ros-args -p use_sim_time:=true
python3 scripts/inspect_map.py maps/warehouse_new.yaml
```

Inspect the wall/shelf alignment and goal coverage. After verifying the fixed
world/map alignment, register the new map:

```bash
mapping_session=$(cat artifacts/latest_mapping_session.txt)
python3 scripts/register_map.py maps/warehouse_new.yaml \
  --mapping-artifacts "$mapping_session" --alignment-verified
```

The flag records your inspection; it does not perform calibration. An occupancy
grid is not a resumable SLAM pose graph. Stop teleoperation and mapping before
starting navigation.

## Saved-map navigation

Using the supplied registered map:

```bash
bash scripts/start_navigation.sh
```

Enable RobotModel in RViz if necessary. Set **2D Pose Estimate** to map `(0,0)`
with the arrow pointing along +X, then wait for navigation/localization to show
active before sending a goal. This uses the known spawn, not simulator truth.

To use the separately saved map instead:

```bash
ros2 launch warehouse_benchmark warehouse.launch.py mode:=navigation \
  map:="$PWD/maps/warehouse_new.yaml"
```

Windows launchers `start_mapping.cmd` and `start_navigation.cmd` invoke the same
workflows in `Ubuntu-24.04`. Stop sessions with Ctrl+C before starting another.

## Automated experiments

Stop manual simulation and teleoperation sessions, then use the benchmark
commands in the [README](../README.md). The runner initializes localization
itself. The latest generated run directory is recorded in
`artifacts/latest_benchmark_session.txt`.

For a different registered map, invoke the suite explicitly with a new output
directory, for example:

```bash
ros2 run warehouse_benchmark suite --map maps/warehouse_new.yaml \
  --output artifacts/comparison_new
ros2 run warehouse_benchmark analyze artifacts/comparison_new
```

See [the protocol](PROTOCOL.md) for outcomes and measurement rules,
[wheel-slip instructions](WHEEL_SLIP.md) for calibration and traction treatments,
and [the demo procedure](DEMO.md) for recording a demonstration.
