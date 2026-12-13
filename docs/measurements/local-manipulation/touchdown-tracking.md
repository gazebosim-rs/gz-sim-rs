<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Humanoid touchdown tracking

The humanoid can correct a descending foot's forward reach using its measured position and speed. It still moves each leg through joint torques and lands on native contacts. A second option measures the height of the chosen landing patch again while the foot is airborne.

![The paired humanoids in gz-web-rs and all 24 measured landing errors](tracked-footholds.jpg)

## Run and watch

From the repository root, use a fresh output directory per command.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  touchdown --track-touchdown --unseen-seed 529 --benchmark
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  touchdown/seed-529/comparison-replay --server --replay --web-viewer 9002
```

Open the [side-by-side gz-web-rs replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) and press Play. At 11.15 seconds on course 529, compare the feet with the yellow target bars. The white dot marks the measured forward position at the first loaded millisecond. Orange is the original sensed gait and teal uses feedback. Both robots retain their native poses with a lateral offset for viewing. The ruler beside them is 100 mm long. Each run also saves its own full native recording.

## Ten local phases

| Phase | Runnable result |
| --- | --- |
| 1. Reproduce the reversed landings | The probe reproduced the original fixed and sensed walks, then matched every link, joint command, foot load and public clock at the selected liftoff. |
| 2. Separate placement from lift | Run the four combinations of horizontal and vertical commands from each of the three matched states. One swing landed 12.70 mm farther forward with the horizontal change alone, and 14.74 mm farther back with the height change alone. |
| 3. Locate the first impact | Record every unload and reload at the native public 1 ms clock. Compare positions at a common time and the additional travel before each foot actually takes load. |
| 4. Track the descending foot | Set `track_touchdown="true"` alongside `sense_terrain="true"`. Bounded position and velocity feedback changes sagittal leg reach while maintaining the requested vertical reach. |
| 5. Hand off to contact and recovery | The first sensed load ends the correction for that swing. An early recovery landing takes priority. The tests cover both feet, an offset inertia, correction limits and reset. |
| 6. Recheck the original three courses | The two walks completed and reset on all 24 placements. Mean absolute error fell from 7.06 to 0.34 mm. |
| 7. Walk fresh terrain | Reserve seeds 529, 1601 and 4093 until the control gains are fixed. All 24 fresh steps completed, including the one landing where feedback increased the error. |
| 8. Remeasure a moving tread | With `refresh_touchdown_height="true"`, resample the chosen footprint at the top of the swing and blend the measured change into the approach. |
| 9. Follow rising and falling landings | Move a tread after takeoff, compare against the walk that holds its original plan, and repeat both walks after reset. The steady-tread control compares every native sample. |
| 10. Measure cost and inspect the impact | Run `--benchmark` in both orders, compare the initial and 20 ms contact impulses, and watch both walks on the same gz-web-rs clock. |

[Matched-state experiments](landing-probe.md) · [Independent qualification and per-course results](touchdown-validation.md)

For a visual comparison of phases 1–5, run the probe and open the `sensed`, `shift`, `height` or `tracked` replay for the same seed and step. Phases 6–7 and 10 share the synchronized native comparison for each course. Phases 8–9 have two native replays for each raised, lowered or stationary tread.

## How the foot is controlled

At each active 1 ms actuator tick, the controller reads the swing foot's world X and its forward velocity. For an offset center of mass it subtracts the angular contribution from the center-of-mass velocity to recover velocity at the foot origin. The commanded change in leg reach is

```text
reach = ramp × heading_projection × clamp(8 × (target_x − foot_x) − 0.30 s × foot_vx, −0.050 m, +0.050 m)
```

The ramp brings feedback in smoothly near the end of the swing. The inverse kinematics holds the requested vertical reach subject to joint limits, and the existing joint motors produce the motion. The contact solver continues to resolve ground reactions. Each gait uses the same public clock and contact refinement settings.

## What changed at touchdown

On three fresh courses, mean absolute forward error fell from 6.65 to 0.45 mm and the 95th percentile fell from 12.05 to 0.78 mm. Both gaits finished every course. Tracking improved 23 of 24 individual placements. On course 4093 step six, the miss grew from 0.96 to 2.92 mm. On one placement in the fresh set, a change in the robot's preceding motion led its terrain planner to choose a different target. Errors use each walk's own target.

Mean incoming absolute forward foot speed fell from 0.257 to 0.037 m/s. The average upward normal impulse over the first 20 ms rose from 3.28 to 4.23 N·s. Placement accuracy improved with a measurable cost in early landing load. The first loaded interval is the first public millisecond with more than 0.001 N·s total upward foot impulse after the longest unloaded flight in each cycle. The recovery controller uses its existing native point-load sensor.

## Change a tread during the swing

![Actual foot landings after the tread rises, falls or stays in place](changing-tread.jpg)

```sh
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- raised --tread-change raise
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- lowered --tread-change lower
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- steady --tread-change steady
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  raised/refreshed/replay --server --replay --web-viewer 9003
```

Watch the [changing-tread replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9003%2F) around 1.2–2.1 seconds. In each pair both walkers use horizontal tracking. The first tread moves just after 1.200 s, while the right foot is airborne. The optional second sample inspects the original landing footprint again at 1.458 s, just before the solve that ends at 1.459 s. Its 27 rays use the original planned heading and lateral lane. A missing range return from that footprint makes the controller report a simulation-step error. One sample per swing cannot detect a later terrain change.

`held/replay` and `refreshed/replay` show the two physical walks. Each pair's `comparison.json` contains the planned and measured elevations, first touchdown time, incoming foot velocity, placement error and first impulse. Moving a simulated fixed tread here is a discrete world edit. The test covers changes of a few millimetres under an unloaded swing foot.

| First tread after the edit | Original → measured top | First load, held / refreshed | First upward impulse, held / refreshed | Forward miss, held / refreshed |
| --- | ---: | ---: | ---: | ---: |
| Raised | 4 → 10 mm | 2058 / 2088 ms | 0.533 / 0.138 N·s | 0.48 / 0.66 mm |
| Lowered | 4 → 1 mm | 2104 / 2092 ms | 0.065 / 0.522 N·s | 0.95 / 0.07 mm |
| Stationary | 4 → 4 mm | 2089 / 2089 ms | 0.136 / 0.136 N·s | Identical |

Every changed-tread walk completed eight steps and reproduced after reset. The native states matched through 1458 ms for the two moving cases and for all 26,001 samples in the stationary pair. The upward contact impulse decreased on the rising tread and increased on the falling tread. [Measured tread changes](tread-height-changes.json)

## Public step cost

The two gaits ran sequentially on CPU 3 of the shared Ryzen 9 9950X3D. Each course ran again with the order reversed. Each timing covers 26,000 native public steps. Recording and observation are outside the timed interval. The physical traces, contact events and replay frames reproduced byte for byte in both orders.

| Course | Original first, original / tracked p95 (ms) | Tracked first, original / tracked p95 (ms) |
| --- | ---: | ---: |
| 529 | 0.605 / 0.608 | 0.968 / 0.988 |
| 1601 | 2.307 / 0.639 | 2.399 / 0.627 |
| 4093 | 3.117 / 2.293 | 2.251 / 2.284 |

The host also ran development and viewer work. The timing varied across courses and changed with run order. These measurements establish the observed latency range. A general speed comparison would need more repetitions under controlled load. [Paired native measurements](tracked-footholds.json)
