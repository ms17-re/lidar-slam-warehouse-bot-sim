#!/usr/bin/env bash
# Use from Ubuntu-24.04, or `wsl -d Ubuntu-24.04 -- bash /mnt/c/.../scripts/start_mapping.sh`.
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$project_dir"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
mkdir -p -- "$project_dir/artifacts" "$project_dir/maps"
if [[ $# -gt 0 ]]; then
  mapping_dir=$1
else
  # A reboot loses the live SLAM process; keep its logs and create a fresh session.
  mapping_dir=$(mktemp -d "$project_dir/artifacts/mapping_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")
fi
if [[ -f "$mapping_dir/robot.sdf" ]]; then
  echo 'Mapping artifacts already exist. Pass a new output directory to preserve the earlier session.' >&2
  exit 1
fi
mkdir -p -- "$mapping_dir" "$project_dir/maps"
mapping_dir=$(cd -- "$mapping_dir" && pwd)
export ROS_LOG_DIR="$mapping_dir/ros_logs"
printf '%s\n' "$mapping_dir" > "$project_dir/artifacts/latest_mapping_session.txt"
echo "Mapping artifacts: $mapping_dir"
echo 'Keep the laptop plugged in. Save checkpoints from another Ubuntu terminal with: bash scripts/save_map_checkpoint.sh'
exec ros2 launch warehouse_benchmark warehouse.launch.py mode:=mapping "artifact_dir:=$mapping_dir"
