#!/usr/bin/env bash
set -eo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$project_dir"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
mode=${1:-development}
shift || true
case "$mode" in
  development|train|validation|test)
    ros2 run warehouse_exploration campaign --phase "$mode" "$@"
    ;;
  fit)
    artifacts/exploration_learning_venv/bin/python -m warehouse_exploration.learning "$@"
    ;;
  analyze)
    python3 -m warehouse_exploration.analysis "$@"
    ;;
  *) echo 'Usage: run_exploration.sh development|train|validation|test|fit|analyze [arguments]' >&2; exit 2;;
esac
