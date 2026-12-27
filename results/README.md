# Results status

The [complete noise/density comparison](comparison/README.md) contains 25 recorded attempts: 24 valid successful missions and one explicitly invalid startup. It includes the results table, metric plots, actual ground-truth paths, archived scenario layouts, paired-seed differences, provenance and the passed recording audit. All valid missions had zero detected collisions and complete localization sample coverage.

The [preliminary baseline](baseline/README.md) is a separate five-trial gate, retained for development history rather than pooled into the final comparison. Exploratory failed runs remain separate in `artifacts/baseline_001`; they are documented as failure cases rather than removed or mixed into a stabilized configuration's results. Full raw comparison data remains in `artifacts/comparison_001`.

The separate [wheel-slip comparison](wheel_slip/README.md) contains 15 attempts: five fresh nominal successes, nine valid low-traction mission failures and one invalid startup. Two collision episodes occurred under the most severe setting. [Physical calibration](wheel_slip_calibration/README.md) verified wheel-odometry/chassis-motion divergence before these missions. The report keeps partial failed paths, localization accuracy and actual endpoint errors separate from the predefined completion criterion.
