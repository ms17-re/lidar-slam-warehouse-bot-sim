# Setup

This project targets **Ubuntu 24.04 amd64, ROS 2 Jazzy and Gazebo Harmonic (gz-sim 8)**. This is a supported combination in [Gazebo's compatibility guide](https://gazebosim.org/docs/harmonic/ros_installation/). Use the ROS-provided Gazebo packages through `ros-jazzy-ros-gz`.

## Linux environment

Use native Ubuntu 24.04 or an Ubuntu 24.04 WSL2 distribution with WSLg. For Windows, follow Microsoft's [WSL installation](https://learn.microsoft.com/en-us/windows/wsl/install) and [GUI application](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps) guides. The supplied `.cmd` launchers expect a distribution named `Ubuntu-24.04`.

Run the remaining commands inside Ubuntu. On WSL, keeping the checkout in the Linux filesystem avoids building and recording bags across the Windows filesystem mount.

## Install and build

```bash
sudo apt update
sudo apt install git

git clone https://github.com/ms17-re/lidar-slam-warehouse-bot-sim.git
cd lidar-slam-warehouse-bot-sim
sudo bash scripts/install_dependencies.sh
source /opt/ros/jazzy/setup.bash
```

The installer checks for Ubuntu 24.04 and installs the ROS repository configuration, ROS desktop, Nav2, the TurtleBot3 simulation, SLAM Toolbox, ROS-Gazebo bridges, and Python analysis tools including Matplotlib, SciPy and Pillow. For manual ROS installation, use the [official Jazzy instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

If rosdep has not been configured on this machine, run `sudo rosdep init` once. Then build and check the project:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --base-paths src --packages-select warehouse_benchmark --symlink-install
source install/setup.bash
python3 scripts/check_project.py
python3 -B -m unittest discover -s tests -v
ros2 pkg prefix nav2_minimal_tb3_sim
gz sim --versions
```

Each new ROS terminal needs both environment files sourced:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Use Ubuntu's system Python with the ROS apt packages. An isolated Python environment can hide ROS modules such as `rclpy`.

## Graphics

Software OpenGL was the working rendering path on the tested WSL host:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Apply it in terminals launching Gazebo, RViz or experiments on that setup. The Windows launchers and benchmark helper already configure software rendering. The tested D3D12 override failed; details are retained in [validation](VALIDATION.md). Performance and graphics compatibility on other hosts require their own checks.

## Check the upstream example

Before running warehouse experiments, confirm the installed stack with the [official Nav2 Jazzy example](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/):

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```

In RViz, use **2D Pose Estimate** to initialize the robot at its location in the example world. Wait for navigation to become active, then send a nearby goal. This example uses its own world and map. Stop it with Ctrl+C before launching the warehouse.

Continue with the [mapping and navigation guide](RUNNING.md), or use the benchmark commands in the [README](../README.md). The registered warehouse occupancy map is included, so remapping is optional.

## Reproducibility

Keep each run's `manifest.json`, `packages.lock.tsv`, configuration, logs and recordings together. They document the installed versions used for that run; they do not constitute a complete restorable operating-system image. Raw `artifacts/` recordings are excluded from Git and need a separate backup.

A minimum hardware specification and real-time simulation performance have not been established. Automated trials hide Gazebo/RViz windows, but the simulated LiDAR still requires a rendering context.
