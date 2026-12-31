# Measured exploration results

18 recorded attempts / 18 expected; 6 complete matched comparisons.

| Policy | Valid / attempts | 90% reached | Timeouts | Final coverage | Collisions | Failed goals |
|---|---:|---:|---:|---:|---:|---:|
| nearest | 6/6 | 6 | 0 | 100.0% | 0 | 0 |
| teacher | 6/6 | 6 | 0 | 100.0% | 0 | 0 |
| learned | 6/6 | 6 | 0 | 100.0% | 0 | 4 |

Unreached thresholds have null time and distance in episodes.csv. Reached-only averages in summary.csv are conditional and must be read with timeout counts. Failures remain in coverage statistics; invalid infrastructure episodes are counted separately. Failed-goal totals include cancellations; summary.csv separates their reasons. Decision latency includes frontier generation and Nav2 path checks; selected-decision latency excludes no-target polling.

Scores use only samples at or before the budget (1 Hz sampling); untrimmed endpoints remain in episodes.csv. Curves carry early terminal coverage to the common budget. Thin traces show individual valid episodes. Videos are recorded-telemetry replays on truth geometry, not simulator screen recordings.
