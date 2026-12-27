#!/usr/bin/env bash
# Start a fresh robot/world using the frozen occupancy map and AMCL.
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$project_dir"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
map_file="$project_dir/maps/warehouse.yaml"
if [[ ! -f "$map_file" || ! -f "$map_file.metadata.json" ]]; then
  echo 'The saved, registered warehouse map is required before navigation.' >&2
  exit 1
fi
mkdir -p -- "$project_dir/artifacts"
navigation_dir=$(mktemp -d "$project_dir/artifacts/navigation_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")
export ROS_LOG_DIR="$navigation_dir/ros_logs"
printf '%s\n' "$navigation_dir" > "$project_dir/artifacts/latest_navigation_session.txt"
echo "Navigation artifacts: $navigation_dir"
echo 'Stop old mapping and teleoperation sessions before starting navigation.'
echo 'In RViz set 2D Pose Estimate at map (0,0), with the arrow pointing right (+X).'
exec ros2 launch warehouse_benchmark warehouse.launch.py mode:=navigation "map:=$map_file" "artifact_dir:=$navigation_dir"
