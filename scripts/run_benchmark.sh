#!/usr/bin/env bash
# New output directory for every run; never pool different suite directories.
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$project_dir"
source /opt/ros/jazzy/setup.bash
source "$project_dir/install/setup.bash"
mode=${1:-baseline}
case "$mode" in
  baseline) flags=(--baseline-only) ;;
  compare) flags=() ;;
  slip) flags=(--experiments "$project_dir/src/warehouse_benchmark/config/experiments_slip.json") ;;
  *) echo 'Usage: bash scripts/run_benchmark.sh [baseline|compare|slip]' >&2; exit 1 ;;
esac
mkdir -p -- "$project_dir/artifacts"
session_dir=$(mktemp -d "$project_dir/artifacts/${mode}_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")
run_dir="$session_dir/run"
printf '%s\n' "$run_dir" > "$project_dir/artifacts/latest_benchmark_session.txt"
export ROS_LOG_DIR="$session_dir/orchestrator_ros_logs"
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
echo "Mode: $mode; output: $run_dir"
echo 'Close manual simulation and teleoperation sessions; keep the laptop plugged in.'
echo 'Automated trials run without visible Gazebo/RViz windows.'
set +e
ros2 run warehouse_benchmark suite --map "$project_dir/maps/warehouse.yaml" \
  --output "$run_dir" "${flags[@]}" 2>&1 | tee "$session_dir/suite.log"
suite_status=${PIPESTATUS[0]}
set -e
if compgen -G "$run_dir/*/trial.json" > /dev/null; then
  ros2 run warehouse_benchmark analyze "$run_dir"
  echo "Analysis: $run_dir/results.md (check completeness.json before reporting a comparison)"
fi
exit "$suite_status"
