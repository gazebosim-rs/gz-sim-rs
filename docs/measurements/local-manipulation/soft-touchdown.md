<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Softer humanoid touchdown

The local Rust walker can change how the hip, knee and ankle motors lower the swing foot. The comparison keeps the floating 75 kg body, all 30 torque actuators, terrain, friction, collision shapes, solver settings and 1 ms actuator clock identical across both walks.

Across 24 landings on three previously unseen courses, the first 20 ms carried **3.73 N·s with tracking and 1.71 N·s with the softer descent**, a 54% reduction. The mean forward miss fell from 0.350 to 0.321 mm. All six walks stayed upright, finished on both feet and repeated exactly after reset.

![The two native walks in gz-web-rs and the measured landing impulses](soft-touchdown-courses.jpg)

The separate three-course repeat set also met the targets. Its first 20 ms fell from 4.23 to 1.67 N·s and the mean forward miss changed from 0.452 to 0.469 mm. The improvement varied by step. On the fresh courses the landing foot briefly unloaded and regained contact 24 times with the softer gait, up from 12. The largest rolling 20 ms impulse across the first 400 ms still fell from 6.97 to 3.57 N·s, and the other foot carried more of the weight early on. The next local iteration targets that transfer of weight after first touch. [Per-course validation and exceptions](soft-touchdown-validation.md)

On course 907 the softened gait triggered fine contact solves on 2,764 of 26,000 ticks, up from 488. The 95th-percentile tick went from 0.64 to 3.63 ms when the tracked walk ran first, and from 0.67 to 3.23 ms in the opposite order. All recorded physics repeated exactly across the two orders. [Per-course timing and contact data](soft-touchdown-scores.json)

## Run the walkers and open gz-web-rs

On the development machine, press Play and inspect step four at 11.15 seconds. Orange and teal mark the tracked and softened walkers. [Open the recorded course](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11998%2F) · [Open the raised tread at 2.15 seconds](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12001%2F)

To reproduce the comparison, use a new output directory for the recording. The recorded `world.sdf` contains the executable controller configuration.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  soft-walk --soft-touchdown --unseen-seed 907 --benchmark
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  soft-walk/seed-907/comparison-replay --server --replay --web-viewer 9002
```

With the [gz-web-rs frontend on port 8082](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend), open [the synchronized replay in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) and press Play. The orange robot uses the previous horizontal tracking controller. Teal uses the softer descent. The two native robots are drawn side by side with a lateral display offset. Yellow ticks indicate their chosen forward positions and white dots show the measured forward positions at touchdown. Once the first 20 ms of load is available, the gauge next to each foot shows its upward impulse. A 20 mm gauge stands for 1 N·s. Each walk's own `replay` directory contains its original recording.

To compare both gaits on a tread that moves while the robot is airborne, use `--soft-touchdown --tread-change raise`, `lower` or `steady` in place of the seed option. Both walkers then measure the landing surface again near the top of the swing. The two native recordings are in `refreshed/replay` and `softened/replay`, and the synchronized view is in `comparison-replay`.

## Control of the descending foot

Set `soft_touchdown="true"` on a walking program with terrain sensing and horizontal touchdown tracking enabled. The nominal and softer trajectories use a half-cosine transition with zero slope at each end. In a 3-second cycle the original descent starts at 1.727 s and ends at 2.091 s. The softer profile starts at 1.457 s and ends at 2.027 s. The controller blends the difference into the vertical leg reach, including the planned terrain elevation. The correction disappears smoothly as the original trajectory catches up. An early balance recovery takes priority.

While the foot is still approaching, the controller applies a bounded forward reach correction proportional to the target position error and to the measured forward velocity of the foot origin. Soft mode uses a position gain of 28 and velocity gain of 0.25 s. The original tracked mode uses 8 and 0.30 s. Both use the same 50 mm cap and yield forward tracking to a sensed load. The motors track their joint references and the native solver determines contact times and impulses.

## Reading a landing

Touchdown is the first loaded millisecond after the longest unloaded swing of that foot in its cycle. Loaded means the foot received more than 0.001 N·s of upward normal impulse during the public millisecond. Sum the first 1, 20 and 100 samples beginning with that interval. The 100 ms result includes weight transfer and any recontact.

`contact-loads.jsonl` records every 1 ms tick for both feet. It includes per-deck and total upward normal impulse, foot position along the course, vertical foot center-of-mass speed, and whole-body center-of-mass height and vertical speed. The verifier checks the exact loading transitions and sums. It also checks the heaviest 1 and 20 ms windows in the first 100 ms so a delayed strike remains visible. Placement error is the distance along the walking direction from the chosen target, measured at that walk's first loaded interval.

Each walk must complete eight steps, load every deck, remain inside the overlap and balance limits, regain at least one second of continuous double support, and repeat after reset. The paired evaluation requires lower average 1 and 20 ms impulses, mean placement error under 1 mm and at most 0.10 mm more than the tracked walker. The three previous courses and three reserved courses are evaluated separately.

## When the landing tread moves

The first tread started 4 mm high. Just after 1.200 seconds, with the right foot airborne, the scene raised the tread 6 mm, lowered it 3 mm or held it still. Both walkers read the same top surface again at 1.458 seconds. Each finished all eight steps, stood on both feet and repeated after reset. The tracked replays on all three treads matched the previous iteration byte for byte.

| Tread and measured top | First load in ms, tracked / softened | First 20 ms in N·s, tracked / softened | Forward miss in mm, tracked / softened |
| --- | ---: | ---: | ---: |
| Raised to 10 mm | 2088 / 2062 | 1.262 / 0.574 | 0.663 / 0.441 |
| Lowered to 1 mm | 2092 / 2045 | 2.534 / 2.102 | 0.073 / 0.232 |
| Steady at 4 mm | 2089 / 2056 | 1.236 / 0.026 | 0.420 / 0.412 |

On the steady tread the softened foot briefly touched, then lifted. Its first 100 ms carried 5.06 N·s even though almost all of that arrived after the first 20 ms. The independent comparison follows each foot through later loss and return of contact. [Measurement definitions and results](soft-touchdown-validation.md) · [Matched-state impacts](soft-touchdown-probe.md)
