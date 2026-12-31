#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
study=${1:?Usage: finalize_exploration.sh STUDY NAVIGATION_GATE NEW_EXPORT_DIR}
navigation_gate=${2:?Navigation gate directory required}
export_dir=${3:?Fresh results export directory required}
colcon build --base-paths src --symlink-install --packages-select warehouse_benchmark warehouse_exploration
source install/setup.bash
python3 scripts/check_project.py
python3 -m unittest discover -s tests -v
python3 -m pytest -q src/warehouse_exploration/test/test_exploration.py
artifacts/exploration_learning_venv/bin/python -m pytest -q src/warehouse_exploration/test/test_learning.py
python3 scripts/verify_exploration_artifacts.py "$study" --output "$study/analysis/recording_audit.json"
for phase in train validation test; do
  python3 scripts/audit_exploration.py "$study/$phase" --output "$study/analysis/${phase}_decision_audit.json"
done
python3 scripts/summarize_exploration_learning.py "$study" --output "$study/analysis"
python3 scripts/export_exploration_results.py "$study" --navigation-gate "$navigation_gate" --output "$export_dir"
