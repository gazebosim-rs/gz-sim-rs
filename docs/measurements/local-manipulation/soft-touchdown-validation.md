<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent soft touchdown comparison

Give the recorder a fresh output directory and all seeds for one cohort, then verify that directory. Each seed directory must contain both `tracked/` and `softened/`. The verifier prints JSON and returns success when the cohort meets the physical and accuracy criteria.

```bash
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  soft-results --soft-touchdown --unseen-seed 907 --unseen-seed 2081 --unseen-seed 5927 --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  soft-results --soft-touchdown --cohort holdout --require-timing
```

The fresh seeds are 907, 2081 and 5927. The repeat cohort contains 529, 1601 and 4093. Seed 73 is a development check. Use `--cohort previous` and `--cohort development` to check those groups independently. The two three-course cohorts contain 24 alternating placements each.

## Criteria fixed before holdout measurement

Each lane must complete all eight placements, reset successfully, travel at least 0.40 m, keep overlap below 1 mm, and finish with at least one second of double support and speed at or below 0.05 m/s. Each swing must retain support on the opposite foot for at least 90% of its duration. The complete course pair must start in the same state and share the same seed, surveyed geometry and gait parameters except for the softened descent switch.

For each three-course cohort separately, the mean upward impulse on the landing foot must decrease in both the first 1 ms and the first 20 ms. Mean absolute touchdown error must stay below 1 mm and no more than 0.10 mm above the paired baseline mean. Each baseline uses horizontal tracking. Targets are the individual controller's selected footholds. The report retains each signed placement error and both selected targets. A missing, failed or mismatched pair suppresses the cohort averages. A complete cohort that misses a numerical criterion retains its measurements and returns failure.

## Measurement

Both feet are observed once per public millisecond. The verifier reconciles deck reactions with foot impulses on all 26,001 ticks, matches the loaded state to the independent unload/reload journal, and checks the 521 decimated trace observations against the full-rate history. It reconstructs the opposite foot's support fraction and end-of-walk double-support duration. It also checks the final deck totals, native replay digest, measured soft command for each softened step, and paired benchmark records.

If the first loaded interval ends at tick `t`, the first 20 ms comprise rows `t` through `t+19`. The first 100 ms comprise rows `t` through `t+99`. Every placement reports both feet's 1, 20 and 100 ms loads and their sum, the largest one-tick and rolling 20 ms impulses within the 100 ms window, and when each peak started. Comparing these peaks with the initial interval reveals a later transfer of load. Vertical momentum balance compares the summed upward normal impulses over 100 ms with the 75 kg robot's COM velocity change plus gravity. The residual is diagnostic. Timing compares the change in each course's measured p95 tick cost, and reports the arithmetic mean of those paired changes.

Over the first 400 ms we also measure the initial uninterrupted contact duration, the largest rolling 1 and 20 ms impulses, and the first block of 30 consecutive landing-foot impulses at or above 0.073575 N·s (10% of body weight at 1 ms). A null onset means sustained transfer was unresolved in that horizon. Reloads count subsequent transitions from at or below 0.001 N·s to above 0.001 N·s through confirmation of the block, or through the last tick in the 400 ms window. Each such reload starts a complete 20 ms sum, including when it begins on the last tick. The summary shows the shortest dwell, counts of shorter dwells and unresolved transfers, and the worst late impulses.

## Measured outcomes

All 48 paired landings across the two cohorts passed traversal, reset and contact-history checks. In the table, each impulse is the cohort mean on the landing foot, measured from its first loaded interval. The controller changed both the vertical descent profile and horizontal tracking gains.

| Cohort | First 1 ms (N·s), tracked → softened | First 20 ms (N·s) | First 100 ms (N·s) | Mean absolute placement error (mm) |
|---|---:|---:|---:|---:|
| Fresh | 0.475 → 0.250 | 3.729 → 1.711 | 10.235 → 6.639 | 0.350 → 0.321 |
| Repeat | 0.341 → 0.138 | 4.228 → 1.673 | 12.182 → 7.915 | 0.452 → 0.469 |

On the fresh courses, 15 of 24 first-tick impulses and 22 of 24 first-20 ms impulses fell. The largest initial regression occurred on seed 2081, step 3, where the first tick gained 0.720 N·s and the first 20 ms gained 0.416 N·s. On the repeat courses, 18 of 24 first-tick impulses and 23 of 24 first-20 ms impulses fell. Seed 1601, step 5 took an additional 4.233 N·s in the first 20 ms. The worst absolute placement errors fell from 0.967 to 0.562 mm on the fresh courses and from 2.918 to 2.055 mm on the repeats.

The stance foot carried more of the first 100 ms load on both cohorts. Its mean rose from 65.078 to 67.853 N·s on the fresh courses and from 63.140 to 66.595 N·s on the repeats. Across both feet the corresponding means changed from 75.314 to 74.492 N·s and from 75.322 to 74.509 N·s.

| Cohort | Worst rolling 20 ms in 400 ms (N·s) | Reload events | Shorter initial contact dwell | Placements without sustained transfer by 400 ms |
|---|---:|---:|---:|---:|
| Fresh | 6.972 → 3.571 | 12 → 24 | 6 of 24 | 3 → 5 |
| Repeat | 10.379 → 5.415 | 8 → 21 | 10 of 24 | 5 → 3 |

The largest fresh 20 ms pulse following a reload rose from 2.591 to 3.081 N·s. Seed 5927, step 5 produced the latter value and did not establish 30 ms of sustained load within the observation window. The worst repeat-course unloaded gap rose from 164 to 354 ms, on seed 4093, step 3 in the softened run. These observations identify intermittent weight transfer as a separate remaining gait issue.

### Step cost and repeatability

The fresh cohort's mean within-seed p95 step-cost change was **+1.020 ms** with the tracked arm first and **+0.870 ms** with the softened arm first. Seed 907 accounted for the largest increases, +2.986 and +2.564 ms. On seed 907, ticks using internal landing refinement rose from 488 to 2,764 of 26,000, crossing the 5% share that can dominate p95. The repeat cohort, recorded with the tracked arm first, averaged +1.410 ms. These wall-time figures describe this shared host.

Reversing the fresh cohort's execution order reproduced all 24 paired placement records, all 48 physical recording files and every per-course physical score byte for byte. Each course contributed seven native files from each arm and two from the comparison replay. The compact score record contains the per-course timings in both orders, the named regression steps, and the per-arm peak, dwell and load-transfer measurements. [Per-course and cohort scores](soft-touchdown-scores.json)
