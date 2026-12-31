#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
artifacts/exploration_learning_venv/bin/python -m pip freeze > artifacts/exploration_learning_venv/packages.lock.txt
artifacts/exploration_learning_venv/bin/python -m pytest -q src/warehouse_exploration/test/test_learning.py
