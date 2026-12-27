#!/usr/bin/env bash
# Ubuntu-24.04 only. Run as root through WSL or with sudo in that distribution.
# Repository setup follows ros2/ros2_documentation jazzy Installation/_Apt-Repositories.rst.
set -euo pipefail
. /etc/os-release
if [[ "${ID}" != ubuntu || "${VERSION_ID}" != 24.04 || "${EUID}" != 0 ]]; then
  echo 'Requires root in Ubuntu 24.04; refusing to change another OS.' >&2
  exit 1
fi
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y curl ca-certificates locales
if ! locale -a | grep -qi '^en_US\.utf8$'; then
  locale-gen en_US.UTF-8
fi
export LANG=en_US.UTF-8
if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
  installer_dir=$(mktemp -d)
  trap 'rm -f -- "$installer_dir/ros2-apt-source.deb"; rmdir -- "$installer_dir"' EXIT
  source_version=$(curl -fsSL --retry 3 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
  curl -fL --retry 3 -o "$installer_dir/ros2-apt-source.deb" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${source_version}/ros2-apt-source_${source_version}.noble_all.deb"
  dpkg -i "$installer_dir/ros2-apt-source.deb"
fi
apt-get update
apt-get install -y ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz ros-jazzy-ros-gz-interfaces ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-rosbag2 \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  python3-matplotlib python3-scipy python3-pil python3-pytest mesa-utils
echo 'Dependency installation finished. Source /opt/ros/jazzy/setup.bash in each ROS terminal.'
