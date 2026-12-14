<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent weight-transfer check

The softened walker is the control. `planted_transfer="true"` adds a motor command after a foot first takes weight. Give the paired recorder a fresh directory, then check both walks against the predeclared criteria. [Numerical results](planted-transfer-scores.json)

```bash
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  plant-results --planted-transfer --unseen-seed 1373 --unseen-seed 3259 --unseen-seed 8087 --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  plant-results --planted-transfer --cohort holdout --require-timing
```

Use `--baseline-first` for the reverse order in a new directory. The previous cohort is 907, 2081 and 5927. Use those seeds with `--cohort previous` on the verifier. Seed 73 and `--cohort development` give a single development comparison.

## Acceptance criteria

Each cohort is scored separately. Every course must finish all eight alternating placements, advance at least 0.40 m, remain below 1 mm peak overlap, regain at least one second of continuous double support, and reproduce its motion after reset. The controller must meet all five criteria over the 24 placements.

1. Reduce the number of reloads before sustained load is confirmed.
2. Reduce either the number of gaps or total time unloaded during the first 400 ms, including any gaps after sustained load.
3. Finish with no increase in the number of unresolved transfers at 400 ms.
4. Keep the mean impulse on the landing foot during the first 20 ms at or below 110% of the paired control.
5. Keep mean absolute forward placement error below 1 mm.

The verifier prints the measurements and exits with failure when any numerical criterion fails. A missing walk, invalid physical record or unequal pair configuration suppresses the entire cohort comparison. [Baseline qualification](soft-touchdown-validation.md)

## How to read the measurements

A loaded interval delivers more than 0.001 N·s of upward normal impulse in 1 ms. Every step is timed from the first such interval following its longest measured swing. A gap begins when the foot becomes unloaded and ends on reload. A gap still open on the 400th sample contributes its duration but has no reload in that window. Sustained load requires 30 consecutive intervals at or above 10% of body weight. The original reload count stops when this block completes, or at 400 ms. The full-window count includes every reload in the 400 ms.

The verifier reconciles all 26,001 full-rate samples with the four deck reactions, both feet's load transitions, solver counts, and periodic state records. For each step it checks the touchdown target and actual position, incoming vertical speed, and first 1, 20 and 100 ms impulses. It records the largest rolling impulse at each duration in the first 400 ms. It also measures the landing foot's forward drift from touchdown, the opposite foot's load, unsupported time and the residual between total vertical normal impulse and the momentum change plus gravity.

The planted motor command must appear one tick after contact and continue for 749 ticks. The verifier checks its recorded previous impulse and independently reconstructs the vertical extension and minimum commanded weight share using squared half-sines. It bounds the horizontal adjustment using the preceding foot position, maximum airborne correction and release taper. The load applied to the foot comes from the contact solver.

Additional observations cover offsets 400–999 ms. They count unloaded milliseconds and measure the largest forward or backward displacement from touchdown. The peak rolling 20 ms impulse includes every window ending in this interval, including those crossing the 400 ms boundary. The landing foot's share of mean vertical load is its impulse divided by the combined foot impulse over offsets 970–999 ms. It is undefined if both feet delivered zero impulse throughout those 30 ms.

## Results

Each row compares the soft control with the planted walk. Counts and unloaded times are totals for 24 placements. The 400 ms and 600 ms intervals are consecutive.

| Measure | Fresh, soft → planted | Previous, soft → planted |
|---|---:|---:|
| Reloads before sustained load | 24 → 18 | 24 → 16 |
| Reloads over 400 ms | 24 → 18 | 26 → 16 |
| Gaps over 400 ms | 27 → 21 | 29 → 18 |
| Unloaded time over 400 ms | 480 → 266 ms | 603 → 229 ms |
| Unloaded time over the next 600 ms | 919 → 223 ms | 515 → 324 ms |
| Unresolved at 400 ms | 2 → 0 | 5 → 0 |
| Mean initial 1 ms impulse | 0.0820 → 0.0814 N·s | 0.2504 → 0.1370 N·s |
| Mean initial 20 ms impulse | 1.449 → 1.473 N·s | 1.711 → 1.609 N·s |
| Mean initial 100 ms impulse | 7.516 → 15.530 N·s | 6.639 → 15.259 N·s |
| Highest 20 ms landing-foot impulse over 400 ms | 4.765 → 11.164 N·s | 3.571 → 10.816 N·s |
| Mean absolute placement error | 0.409 → 0.419 mm | 0.321 → 0.439 mm |

### Fresh courses

All 24 placements completed and the cohort passed all five criteria. The longest gap in the first 400 ms fell from 138 to 30 ms. Every planted foot acquired sustained load by 89 ms after touchdown. Two soft landings were still unresolved at 400 ms. The opposite foot carried load throughout all 48 observation windows.

The landed foot took an average of 63.15 N·s over 400 ms, up from 29.75 N·s. The opposite foot took 233.44 N·s, down from 266.77 N·s. The total changed from 296.52 to 296.59 N·s. All 24 landing-foot rolling peaks over 20 ms increased. The highest 20 ms total across both feet over the first second rose from 17.54 to 20.38 N·s. For scale, a stationary 75 kg body at 9.81 m/s² needs 14.715 N·s over 20 ms.

Only seed 3259 met all five criteria by itself. On seed 1373 the initial 20 ms mean rose from 1.031 to 1.371 N·s. On 8087 early reloads rose from six to seven. Across the cohort, 12 placements lost accuracy. Worst error fell from 1.754 to 1.101 mm while the 95th percentile rose from 0.568 to 1.053 mm. Worst forward-axis displacement in the first 400 ms fell from 11.11 to 8.13 mm. In the following 600 ms it rose from 19.60 to 21.41 mm.

### Previous courses

All 24 placements completed and the cohort passed all five criteria. Every planted foot acquired sustained load by 95 ms. Seed 907 exceeded the 20 ms limit when scored alone, with a mean of 2.037 N·s against 1.596 N·s for the control. The other two passed individually.

Nineteen placements lost accuracy. Worst absolute placement error rose from 0.562 to 1.074 mm. Worst forward-axis displacement fell from 29.49 to 7.62 mm in the first 400 ms and from 31.98 to 19.17 mm in the next 600 ms. The highest 20 ms two-foot total over the first second rose from 17.54 to 20.56 N·s.

## Repeatability and cost

Reversing the execution order reproduced all 96 non-timing files byte for byte. Both controllers gave identical full-rate observations through their first impact on all six courses. The previous cohort reproduced the soft control from its earlier qualification, including every native reaction. The new contact log adds the solver count for each tick.

The benchmark used the same CPU core on an AMD Ryzen 9 9950X3D for both orders. The averages below use one p95 per walk. Negative values indicate cheaper steps. A refined tick uses four solves.

| Cohort | Refined ticks out of 78,000, soft → planted | Mean p95 change, soft first | Mean p95 change, planted first |
|---|---:|---:|---:|
| Fresh | 4,647 → 2,348 | −544 µs | −462 µs |
| Previous | 9,604 → 4,455 | −1,008 µs | −1,090 µs |

On seeds 1373, 907 and 2081, the fraction of refined ticks fell below 5%, coinciding with a large drop in p95. On 3259 and 8087 the timing difference changed sign with execution order. The recorded solver counts are deterministic while wall time depends on host load.
