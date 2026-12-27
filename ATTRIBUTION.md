# Attribution and licenses

Original source, configuration, warehouse box layout, documentation and evaluation code in this folder are MIT licensed; see [LICENSE](LICENSE). Update the placeholder maintainer name/email before publication. No other workspace project's code or assets were copied or changed.

| Component | Upstream and license | Use here |
|---|---|---|
| TurtleBot3 Waffle simulation / URDF / meshes | [nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation), Apache-2.0 ([license](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation/blob/main/LICENSE)); model lineage ROBOTIS TurtleBot3, maintained for this simulation by ROS navigation contributors | Installed dependency `nav2_minimal_tb3_sim`; reuse robot geometry, inertias, joints, differential drive and sensor definitions |
| Nav2 | [navigation2, Jazzy branch](https://github.com/ros-navigation/navigation2/tree/jazzy), Apache-2.0 | Installed launch files, parameters, map server, AMCL, planner/controller/actions and RViz configuration |
| SLAM Toolbox | [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox), LGPL-2.1 | Installed mapping algorithms and launch entry point |
| Gazebo Harmonic | [gz-sim](https://github.com/gazebosim/gz-sim), Apache-2.0 | Simulation, built-in physics, LiDAR, contact and pose systems |
| ROS–Gazebo integration | [ros_gz](https://github.com/gazebosim/ros_gz), Apache-2.0 | Spawn utility and message bridges |

No upstream robot meshes or source files are vendored into this repository. The Apache-2.0 text and installed robot package copyright notice are included in `third_party/`. Runtime SDF is derived from the installed upstream xacro: changes set LiDAR noise, remove the unused depth camera sensor and add contact/pose measurement plugins. Runtime Nav2 YAML derives from the installed upstream defaults, with simulation time, command message type and initialization behavior explicitly set, 1000 ms BT acknowledgement/cancellation deadlines, 0.20 m/rad stopping targets and MPPI visualization disabled. Their upstream licenses continue to apply to generated derivatives. The per-run hashes/package versions identify the exact installed versions, rather than assuming the linked development branches are the run versions.

If distributing the generated robot SDF, meshes or copied upstream configurations with a demo artifact, include the upstream Apache-2.0 license, applicable copyright and NOTICE text from the exact installed/source version, and a change notice describing the instrumentation above. Do not relabel third-party materials as MIT. The generated world boxes and layout are original and use no external texture, Fuel asset or warehouse model.

This is integration/configuration of SLAM Toolbox and Nav2 plus original evaluation work. It is not an implementation of their SLAM, AMCL, path-planning or control algorithms. TurtleBot is a name associated with its upstream owners; no endorsement is implied.
