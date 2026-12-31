# Resume bullets: measured simulation pilot

- Integrated ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox and Nav2 with autonomous frontier selection; evaluated three target-selection policies in 18 held-out simulation rollouts across three layouts and two seeds, all reaching full reachable-area coverage without collisions.
- Trained a 897-parameter CPU behavior-cloning scorer on 43 heuristic-teacher decisions, achieving 10/12 validation agreement; measured 34.7 s mean time to 90% coverage versus 25.3 s for the teacher, documenting the gap through closed-loop evaluation.
- Built seeded world resets, observation-only datasets, masked candidate learning, isolated ground-truth coverage evaluation, recording audits and reproducible plots/videos; verified 25 tests and six matched three-policy conditions.

These describe integration and original evaluation work, not implementation of SLAM or Nav2 algorithms. Keep the simulation and small-sample qualifications when shortening them.
