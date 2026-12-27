# Supported Linux setup

Target: Ubuntu 24.04 LTS amd64, ROS 2 Jazzy, Gazebo Harmonic / gz-sim major 8. Use the ROS repository's Gazebo vendor packages via `ros-jazzy-ros-gz`; do not add a competing Gazebo release repository. The official [Gazebo compatibility table](https://gazebosim.org/docs/harmonic/ros_installation/) and [Nav2 Jazzy setup guide](https://docs.nav2.org/jazzy/configuration_and_development/first_time_robot_setup_guide/gazebo/) support this combination. [ROS installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) provide current repository/key setup commands. That ROS page was access-blocked in the build session; follow it directly on the target rather than using a copied, potentially obsolete key-install command.

The host is Windows NT 10.0.26300. Its older `Ubuntu` WSL2 distribution reports Ubuntu 26.04.1; it was left unchanged. A separate `Ubuntu-24.04` distribution is now installed and reports Ubuntu 24.04.5. The project dependencies were installed there on 2026-12-26 using the official ROS apt-source package (1.3.0~noble), and the project built successfully. Do not install Jazzy Ubuntu 24.04 packages into the older distribution.

The tested host graphics path is `LIBGL_ALWAYS_SOFTWARE=1` (Mesa llvmpipe). A diagnostic `GALLIUM_DRIVER=d3d12 glxinfo -B` reported Intel Arc acceleration, but Gazebo then failed with a D3D12 device-removal/GLX error. Software rendering completed a short official Nav2 goal and the stationary warehouse smoke check. This is functional validation, not a laptop performance benchmark; CPU rendering may be slower. See [validation](VALIDATION.md) for the RViz shutdown/display caveats. No Windows GPU driver or global graphics setting was changed.

For this existing installation, the project was built in the original folder under `/mnt/c/Users/tired/Projects/Robotics/Simulated warehout robot with LiDAR SLAM`; source edits and build artifacts stay in that project. Double-click `start_mapping.cmd` on Windows for mapping, or run `LIBGL_ALWAYS_SOFTWARE=1 bash scripts/start_mapping.sh` from its root in Ubuntu-24.04. The launcher creates a fresh timestamped artifact directory automatically and records it in `artifacts/latest_mapping_session.txt`. An optional explicit directory is also accepted and will be protected against overwriting an earlier robot SDF. While mapping runs, `bash scripts/save_map_checkpoint.sh` saves a distinct occupancy-grid checkpoint; this does not save a resumable SLAM pose graph.

Practical choices:

* Prefer native Ubuntu 24.04 (a dedicated machine or a separately installed Linux environment) for predictable Gazebo graphics.
* On Windows, install a **separate Ubuntu 24.04 WSL2 distribution** with WSLg, following [Microsoft's WSL installation guide](https://learn.microsoft.com/en-us/windows/wsl/install) and [Linux GUI app guidance](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps). In an administrator PowerShell, `wsl --list --online` identifies available distributions; if `Ubuntu-24.04` is listed, `wsl --install -d Ubuntu-24.04` installs it. This project has not installed or modified any distribution. Update your Windows GPU driver with WSL support and verify an OpenGL GUI application before Gazebo. WSLg usability is a host-dependent integration check, not guaranteed here.

For a fresh machine, complete the official ROS Jazzy apt-repository setup and install `ros-jazzy-desktop`. The reproducible dependency script is `scripts/install_dependencies.sh` (requires root, guards Ubuntu 24.04); it follows the [official documentation source](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/_Apt-Repositories.rst). The equivalent additional dependencies are:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz ros-jazzy-ros-gz-interfaces ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-rosbag2 \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  python3-matplotlib python3-pytest
```

Copy **only this project folder** into a Linux filesystem workspace such as `~/warehouse_benchmark` for better WSL build/bag I/O. The project folder itself is the colcon workspace (contains `src/`). No sibling robotics project is needed. In that root:

```bash
# If rosdep is not initialized yet, run sudo rosdep init once.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install
source install/setup.bash
python3 scripts/check_project.py
python3 -B -m unittest discover -s tests -v
ros2 pkg prefix nav2_minimal_tb3_sim
gz sim --versions
```

Use the system Python with ROS apt packages, not an isolated pip environment that hides `rclpy`. If Python packaging fails, inspect the apt/ROS environment before adding pip dependencies. Optional ROS lint packages are not needed for the portable tests.

Start with the **unmodified official Nav2 example** in the README and complete its acceptance checklist before warehouse integration. Plan for a modest desktop with around 8 GB RAM and accelerated graphics; this is a design budget, not a measured minimum. The world has seven fixed boxes plus up to six crates, no warehouse mesh downloads, no camera sensor, a 360-ray 5 Hz LiDAR inherited from the model and a 250 Hz physics step. Use no GUI/RViz during automated trials. Record actual real-time factor and resource use when validating the laptop budget.

After a successful installation, keep the run's `packages.lock.tsv` with its results. For stronger long-term reproducibility retain an Ubuntu image or apt package snapshot, since ordinary apt repositories can stop offering older patch versions. Never describe a package list alone as a complete restorable OS image.
