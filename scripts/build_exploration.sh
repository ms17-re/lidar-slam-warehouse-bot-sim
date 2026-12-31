#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-select warehouse_benchmark warehouse_exploration
source install/setup.bash
python3 -m pytest -q tests/test_core.py src/warehouse_exploration/test/test_exploration.py
ros2 launch warehouse_exploration exploration.launch.py --show-args
