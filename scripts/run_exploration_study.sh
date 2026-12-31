#!/usr/bin/env bash
# A complete study is intentionally serial: one simulator at a time.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
bash scripts/verify_exploration_learning.sh
study=${1:?Usage: run_exploration_study.sh NEW_OUTPUT_DIR [EXISTING_DEVELOPMENT_DIR]}
if [[ -e "$study" ]]; then echo 'Use a fresh output directory' >&2; exit 2; fi
mkdir -p "$study"
study=$(realpath "$study")
development=${2:-"$study/development"}
if [[ $# -lt 2 ]]; then
  bash scripts/run_exploration.sh development --policies teacher nearest --output "$development"
fi
python3 scripts/check_exploration_gate.py "$development"
printf '%s\n' "$development" > "$study/development_source.txt"
bash scripts/run_exploration.sh train --output "$study/train"
bash scripts/run_exploration.sh validation --output "$study/validation"
bash scripts/run_exploration.sh fit --train "$study/train" --validation "$study/validation" --output "$study/model"
bash scripts/run_exploration.sh test --policies nearest teacher learned --model "$study/model/policy.json" --output "$study/test"
bash scripts/run_exploration.sh analyze "$study/test" --output "$study/analysis"
echo "Study completed: $study/analysis/results.md"
