<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Verifying humanoid touchdown tracking

The Rust verifier compares where each foot first bears weight with the foothold its controller selected. The baseline is the sensed walker. The candidate uses the same terrain, starting state and sensing policy with touchdown tracking enabled.

## Run the comparison

From the workspace root, use a fresh output directory. Each seed runs both walkers for 26 simulated seconds and repeats both after reset.

```bash
cargo run --release --locked -p gz-sim-cli --example terrain_walk -- \
  touchdown-holdout --track-touchdown --benchmark \
  --unseen-seed 529 --unseen-seed 1601 --unseen-seed 4093

cargo run --release --locked -p gz-sim-cli --example verify_footholds -- \
  touchdown-holdout --cohort holdout --require-timing > touchdown-holdout.json
```

The fresh evaluation uses seeds 529, 1601 and 4093. The diagnostic cohort uses the previous evaluation seeds 127, 701 and 2027 (`--cohort previous`). Seed 73 is the development cohort (`--cohort development`). The verifier selects the full named cohort. A missing arm, failed recording, missing placement or mismatched pair produces a nonzero exit, a reason in the JSON output and a null cohort accuracy result.

## Read the measurements

* Each walk must make eight alternating steps, advance at least 0.4 m, stay below 1 mm peak overlap, regain at least one second of continuous double support and reproduce the trajectory after reset. The verifier checks the four deck geometries against the seed, checks the two starting states and verifies that the two worlds differ only by the tracking switch.
* A touchdown is the first 1 ms interval with more than 0.001 N·s upward foot impulse after an unloaded interval. For each cycle, the verifier reconstructs its longest swing from all foot contact transitions in `touchdowns.jsonl`. It checks the liftoff and touchdown times, measured foot center, chosen target, incoming velocity and first impulse against the full-rate result. It requires nonzero feedback during each tracked swing, corroborates it from sampled controller commands and checks the 50 mm correction limit. It also checks all 521 sampled contact states and the terminal center-of-mass motion against the trace, and verifies the native replay size and checksum.
* Each signed error is the measured touchdown X minus that run's chosen X, in metres. The report keeps the two targets and measured positions side by side. Aggregate accuracy uses all 24 paired placements. The mean absolute error gives every placement equal weight. The worst error and nearest-rank 95th percentile use absolute distances. A completed comparison passes qualification even when tracking loses on accuracy.
* The independent contact events verify the incoming foot velocity and first impact impulse. The 20 ms cumulative impulse is taken from the full-rate recorder. Final double-support time measures recovery. The per-seed step cost comes from the recorder's monotonic clock around each public physics step. The aggregate timing change is the mean of three within-seed changes in p95. Each per-run timing summary stays in the JSON. To investigate order effects, repeat the two simulations in a new directory with `--tracked-first`.

## Measured accuracy on reserved courses

Both walkers completed 24 of 24 placements. Tracking reduced the mean absolute touchdown error from **6.653 to 0.452 mm** (93.2%). The 95th-percentile absolute error fell from 12.047 to 0.778 mm and the worst error from 12.148 to 2.918 mm. All three course means improved. On seed 4093, step six landed 2.918 mm short with tracking and 0.964 mm short with sensing alone. The selected targets matched on 23 placements. On seed 1601, step five, the two walkers chose 524 and 512 mm respectively, so each error is measured against its own target.

| Reserved seed | Sensed mean absolute error (mm) | Tracked mean absolute error (mm) | Tracked peak overlap (mm) | Tracked final double support (s) |
|---:|---:|---:|---:|---:|
| 529 | 6.901 | 0.270 | 0.483 | 2.911 |
| 1601 | 7.593 | 0.396 | 0.496 | 2.911 |
| 4093 | 5.464 | 0.690 | 0.500 | 2.913 |

More accurate placement came with harder landings on these courses. The first loaded millisecond delivered an average upward impulse of 0.234 N·s with sensing alone and 0.341 N·s with tracking. The maxima were 1.684 and 2.946 N·s, respectively. The 20 ms cumulative impulse averaged 3.276 and 4.228 N·s.

The separate previous-course cohort also completed 24 of 24 placements. Its mean absolute error fell from 7.057 to 0.343 mm and its worst error from 19.499 to 0.947 mm. The numerical results cover eight alternating steps on each set of millimetre-high decks.

Reversing the execution order reproduced the 24 touchdown positions, targets and impulses exactly. The within-seed p95 step-cost change averaged −0.830 ms when sensing ran first and −0.573 ms when tracking ran first. Its sign depended on the course and, for seed 4093, on execution order. [Per-run timings](touchdown-tracking.md#public-step-cost)
