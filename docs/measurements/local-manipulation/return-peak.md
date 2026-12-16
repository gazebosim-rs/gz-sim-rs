<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# How hard does the returning foot land?

The left foot grazes a step at 22.912 s, loses contact one millisecond later
and hits it again. This replay compares the previous and revised optional
cushion on course 1559, step eight. Both walkers have the same 75 kg mass,
joint drives, terrain, friction, native solver and 1 ms actuator clock.

![Two humanoids and their measured ground reactions at the return to the tread](return-peak.jpg)

## Measurements

At 22.938 s the previous controller delivered 4.684 N·s through the left
foot and 0.846 N·s through the right. The revised peak arrived ten ticks
later, with 2.686 N·s on the left and 0.792 N·s on the right. The combined
peak fell **37.1%**. The foot sustained load 46 ms after first contact in
both runs. Estimated sliding at its loaded contact points increased from
19.48 to 26.81 mm over the following second.

| Step-eight peak | Previous cushion | Revised cushion |
| --- | ---: | ---: |
| Upward normal impulse in 1 ms | 5.530 N·s | 3.478 N·s |
| Upward ground impulse including friction in 1 ms | 5.529 N·s | 3.477 N·s |
| Impulse inferred from whole-body motion in 1 ms | 5.515 N·s | 3.471 N·s |
| Upward normal impulse in 20 ms | 20.321 N·s | 20.269 N·s |
| Upward ground impulse including friction in 20 ms | 20.304 N·s | 20.259 N·s |
| Impulse inferred from whole-body motion in 20 ms | 20.282 N·s | 20.241 N·s |

The native diagnostic sums each contact's normal impulse and each manifold's
friction impulse once per solve, in world coordinates. The reported component
is vertical. Each row uses its own maximum. Actuator telemetry gives the
requested motor adjustment before the combined travel limit.

On the previous matched landing on course 1373, the 1 ms / 20 ms peaks
went from 3.964 / 18.296 to 3.955 / 18.292 N·s. The earlier lowered-tread
case kept both previous peaks, 3.797 / 20.208 N·s. Over whole walks on
lowered, raised and stationary treads the two cushion revisions also
produced the same worst 1 ms and 20 ms pushes. The known 5927 control
retained its 5.705 / 20.974 N·s peaks.

### Whole walks and unseen terrain

Each set contains three eight-step walks. The table shows the worst value
across all 24 landings, with both feet included. Every walk completed its
reset. Sustained support means the landing foot carries at least 10% of
body weight for 30 consecutive milliseconds.

| Course seeds | 1 ms, previous → revised (N·s) | 20 ms, ordinary planting / previous / revised (N·s) | Latest sustained start | Mean forward error |
| --- | ---: | ---: | ---: | ---: |
| 1373, 3259, 8087 | 3.964 → 3.955 | 20.377 / 19.604 / 19.601 | 59 ms | 0.417 mm |
| 1559, 3167, 6863 | 5.530 → 3.478 | 21.040 / 20.321 / 20.269 | 63 ms | 0.418 mm |
| 1061, 4231, 7753 | 7.049 → 4.943 | 20.377 / 21.657 / 22.239 | 104 ms | 0.409 mm |
| 1123, 4481, 7907 | 2.411 → 2.411 | 19.473 / 19.473 / 19.473 | 64 ms | 0.462 mm |

The first two sets meet both impulse targets. Course 1061 accounts for its
set's trade-off. It had a lower single-tick peak and a **2.7% harder
20 ms push** than the previous cushion. The last set was first evaluated
after the final controller was selected. Its peak measurements equaled the
previous cushion's, so it shows no additional benefit. The verifier reports
the latter two sets as unqualified under the strict improvement criteria.

### Cost per simulated millisecond

These are release-build wall-clock p95 times in milliseconds across 26,000
ticks per walk. Each pair used the same CPU core, the same course and both
execution orders. Independent courses ran concurrently. The original three
walks produced identical physical scores in both orders.

| Course | Previous first (previous → revised) | Revised first (previous → revised) |
| --- | ---: | ---: |
| 1559 | 1.039 → 0.675 | 0.617 → 0.903 |
| 3167 | 1.218 → 0.642 | 0.658 → 0.885 |
| 6863 | 2.722 → 3.367 | 2.271 → 2.346 |

A separate four-run repeat on course 1559 kept all runs on one core.
Previous then revised gave 0.614 → 0.575 ms. With order reversed the revised
controller took 0.557 ms and the previous one 0.557 ms. Across all measurements,
the timing difference depends on the course and run order.

## Run the matched strike and see it in gz-web-rs

Run these commands from the root of gz-sim-rs in a new output directory.
The detached checkout selects the controller and recorder used for these
measurements, including when running from a later release.
The first run generates a native replay and compares the incoming state
and the two peak impulses with the archived shipping measurements.

```sh
export RUSTC_WRAPPER=
run_dir="$PWD/artifacts/return-peak-demo"
mkdir -p "$run_dir"
git worktree add --detach "$run_dir/revised-source" fc80bd59a9a44e820bf9e5424aa3f692f4c09fc7
cd "$run_dir/revised-source"
cargo run --locked --release -p gz-sim-cli --example soft_touchdown_probe -- \
  "$run_dir/revised" --return-peak \
  --reference docs/measurements/local-manipulation/return-peak-shipping.json
```

To generate the orange walker, build the same recorder against the previous
controller. Only the example instrumentation is copied into the detached
checkout. The scene and physics crates come from the shipping commit.

```sh
git worktree add --detach "$run_dir/shipping-source" eb756a08e759ea049397f28b0507f05151903734
cp --parents crates/gz-sim-cli/examples/soft_touchdown_probe.rs \
  crates/gz-sim-cli/examples/soft_touchdown_probe/peak.rs \
  crates/gz-sim-cli/examples/soft_touchdown_probe/recontact.rs \
  crates/gz-sim-cli/examples/walking_robot/sensors.rs \
  crates/gz-sim-cli/examples/terrain_landing_probe/recording.rs "$run_dir/shipping-source/"
cargo run --manifest-path "$run_dir/shipping-source/Cargo.toml" --locked --release \
  -p gz-sim-cli --example soft_touchdown_probe -- "$run_dir/shipping" --return-peak \
  --reference docs/measurements/local-manipulation/return-peak-shipping.json
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  "$run_dir/comparison" --compare-return-peak "$run_dir/shipping" "$run_dir/revised"
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  "$run_dir/comparison" --server --replay --web-viewer 12025
```

The orange and teal dots show the instantaneous upward normal force, the
matching bars retain the highest force in the clip, and the blue marks show
the trailing 20 ms mean. The white bar marks standing weight. A slider tick
is one simulated millisecond. The force scale uses both feet together.
[Start the gz-web-rs frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)
· [Open this comparison](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12025%2F)

## What the controller measures

When the landing foot first loses support, measure its downward
center-of-mass speed `u`. Let `f = max(0, 1 − (0.115 / u)²)` for an active
response. This is the fraction of its vertical kinetic energy above the
nominal engagement speed. The gate starts at 1.25 mm of projected excess
travel `0.150 u f` and increases linearly to full strength at 2.50 mm.
At each subsequent tick, use the last measured downward speed `v` to
request up to 8 mm of retreat, `min(0.008, 0.150 v f)` metres times that
gate. Add the retreat to the existing load-feedback target, cap the combined
request at ±13 mm, and apply the original ramp and release. This changes
the joint motor reference. The native solver still computes contact and
joint reactions.

The comparison hashes 22,914 samples of link motion, motor commands and
normal reactions through the first loss of support and checks the 12 native
cached contact points at that instant. The two walks then evolve separately.
For each landing, the scorer searches every complete 1 ms and 20 ms window
in the following second. The horizons may peak at different times. Measured
normal impulses exclude friction. The independent body-motion estimate uses
mass times the change in vertical velocity plus the gravitational impulse.

## Score a whole course

Use the same release benchmark flags for both revisions. Run the shipping
build from its detached checkout, substitute the corresponding output
directory, and vary the seed. `--baseline-first` reverses which gait runs
first. The verifier checks the generated terrain, actual touchdown events,
normal impulses and both command histories before comparing their peaks.

```sh
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  "$run_dir/current-walk" --cushion-recontact --unseen-seed 1559 --benchmark
cargo run --locked --release --manifest-path "$run_dir/shipping-source/Cargo.toml" \
  -p gz-sim-cli --example terrain_walk -- \
  "$run_dir/shipping-walk" --cushion-recontact --unseen-seed 1559 --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  "$run_dir/current-walk" --cushion-recontact --unseen-seed 1559 \
  --previous-cushion "$run_dir/shipping-walk" --require-timing
```
