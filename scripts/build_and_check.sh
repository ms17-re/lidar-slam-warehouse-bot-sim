#!/usr/bin/env bash
# Run from the project root, inside Ubuntu-24.04, as your normal Linux user.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
mkdir -p artifacts/ros_logs
mkdir -p artifacts/setup
export ROS_LOG_DIR="$PWD/artifacts/ros_logs"
dpkg-query -W -f='${Package}\t${Version}\n' > artifacts/setup/packages.lock.tsv
colcon build --base-paths src --packages-select warehouse_benchmark --symlink-install
source install/setup.bash
python3 scripts/check_project.py
python3 -B -m unittest discover -s tests -v
python3 -c 'import rclpy, nav2_msgs.action, ros_gz_interfaces.msg, tf2_ros; import warehouse_benchmark.mission, warehouse_benchmark.suite; print("ROS runtime imports passed")'
ros2 launch warehouse_benchmark warehouse.launch.py --show-args
ros2 pkg prefix nav2_minimal_tb3_sim
gz sim --versions
glxinfo -B | tee artifacts/setup/graphics.txt
