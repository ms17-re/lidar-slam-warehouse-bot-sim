# Demo recording procedure

Record only after completing the Linux integration checklist. OBS Studio or a desktop recorder is sufficient; this project does not automate recording, upload anything or add music.

1. Record the terminal showing `/etc/os-release`, `ROS_DISTRO`, `gz sim --versions` and the selected trial manifest. Show the project title and briefly state that the work integrates upstream mapping/navigation and contributes the benchmark framework.
2. Show the official Nav2 example starting successfully, then stop it. Launch warehouse mapping with the README's single command. Place Gazebo and RViz side by side; show LiDAR scans, the TF tree and occupancy-map growth during slow teleoperation. Avoid editing out failures without explaining them.
3. Save the real map on screen. Explain the fixed map/world alignment and show the registration metadata only after checking wall landmarks. Stop mapping and teleoperation.
4. Launch saved-map navigation. Explain that AMCL now localizes in the frozen map and SLAM Toolbox is no longer running. If the robot is hidden, enable RobotModel. Initialize the fixed starting pose and show receiving, packing, dispatch and home goals using RViz or the mission runner.
5. Show a baseline suite, its recorded trial outcomes and the baseline gate. Then show one measured noise condition and one added-crate condition. Label noise standard deviation and crate count on screen. State that added crates differ from the saved map.
6. Run the analyzer on that exact artifact directory and show its table and plots. Give trial counts, invalid-trial counts, success intervals, time/path selection and localization coverage. Show a real failure case if one occurs; do not stage it as a measured spontaneous failure.
7. Show the recorded wheel-slip calibration plot and separate delivery comparison when available; wheel odometry and chassis motion diverge under low traction. Close with limitations: static small world, simplified physics, stochastic execution and software-only validation. Fill the resume template only with values traceable to the archived results.

Capture simulation time as well as the desktop clock so a slow laptop does not appear to achieve wall-time real-time performance. Record at a modest resolution, e.g. 1280×720/30 fps, and note that recording can affect wall-clock simulation speed. Do timed evaluation with recording disabled unless recording overhead is itself controlled.

Keep the raw recording, edited demo, map hashes, configuration, result tables, plots and artifact manifest together. Include attribution when showing reused robot assets. The demo is evidence for the recorded software versions and scenario only, not proof of physical warehouse deployment.

The existing measured dataset is `artifacts/comparison_001`, with selected exports in `results/comparison`. It has 25 attempts, 24 valid completions and one invalid startup; do not present this as 25 successful missions. Show the retained startup result, passed recording audit, metric figure, truth paths and seed-11 scenario layouts. State that five seeds per condition provide limited certainty. Record a new demo session separately rather than altering the archived experiments.
