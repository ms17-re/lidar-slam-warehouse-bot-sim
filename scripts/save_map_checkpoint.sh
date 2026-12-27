#!/usr/bin/env bash
# Save an occupancy-grid checkpoint while mapping is still running.
# This does not serialize the SLAM pose graph or provide automatic mapping resume.
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$project_dir"
source /opt/ros/jazzy/setup.bash
pointer="$project_dir/artifacts/latest_mapping_session.txt"
if [[ ! -f "$pointer" ]]; then
  echo 'Start mapping with start_mapping.cmd or scripts/start_mapping.sh first.' >&2
  exit 1
fi
IFS= read -r mapping_dir < "$pointer"
if [[ ! -f "$mapping_dir/launch_config.json" ]]; then
  echo 'The recorded mapping session has no launch configuration. Start mapping first.' >&2
  exit 1
fi
checkpoint_dir=$(mktemp -d "$mapping_dir/checkpoint_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")
echo "Saving occupancy-grid checkpoint to: $checkpoint_dir/map"
ros2 run nav2_map_server map_saver_cli -f "$checkpoint_dir/map" --ros-args \
  -p use_sim_time:=true -p save_map_timeout:=10.0
echo 'Checkpoint saved. It preserves the occupancy map, not a resumable SLAM session.'
