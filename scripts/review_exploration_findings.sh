#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
study=${1:?Study directory required}
python3 scripts/analyze_policy_disagreements.py "$study" --output "$study/analysis/policy_disagreements.json"
python3 scripts/check_exploration_videos.py "$study/analysis"
