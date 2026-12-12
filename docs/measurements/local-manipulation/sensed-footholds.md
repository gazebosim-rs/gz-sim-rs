<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Choosing footholds from sensed terrain

A 75 kg humanoid walked eight alternating steps on each of three unseen courses.
The walking controller used downward range measurements to pick a forward foot
position and the swing height for each placement. The robot reached the exit
floor on all three and finished with both feet supporting it. The fixed gait
also completed all three courses.

![Matched gz-web-rs views on the fifth step of seed 701](sensed-footholds.jpg)

## Run a comparison

From a source checkout, use a fresh output directory. Each seed runs twice per
gait, including a full reset. The fixed and sensed simulations start with
identical robot states and terrain.

```sh
export RUSTC_WRAPPER=
cargo run --release --locked -p gz-sim-cli --example terrain_walk -- \
  unseen --unseen-seed 127 --unseen-seed 701 --unseen-seed 2027 --benchmark
cargo run --release --locked -p gz-sim-cli --bin gz-sim-rs -- \
  unseen/seed-701/sensed/replay --server --replay --web-viewer 9002
```

With gz-web-rs running on port 8082, open the [sensed replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) and press Play.
Watch the right foot around 14.1 seconds on seed 701. To compare the fixed
walk beside it, serve `unseen/seed-701/fixed/replay` on port 9003 and
open the [fixed replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9003%2F).
Each course writes its eight measured landing differences to `comparison.json`.
The two mode directories contain the starting SDF, individual report, 50 ms
trace and native recording. Failed simulations retain their cause and available
recorded frames. Omitting the seed option runs the original six terrain courses.

## How the walker chooses

Set `sense_terrain="true"` on an admitted SDF walking program. At the start of
each three-second step the controller samples the current collision world,
starting the rays 150 mm above the higher foot center and looking down 400 mm.
The sensor sees enabled solid fixed geometry, including platforms repositioned
while paused. The current sole uses its physical bottom face and orientation.
The proposed level footprint uses measured yaw and the gait's lateral lane.
Each footprint uses nine longitudinal positions across three lateral rows.

The controller scores five candidates along world X at the nominal position
and 12 or 24 mm in either direction. Each candidate needs 27 valid heights.
Its score in meters is the highest support minus the mean support height,
plus 0.015 times its distance from nominal. The lowest score favors level
support across the sole while limiting stride changes. Nine intermediate
footprints sample the swing corridor. The planned peak lies 52 mm above the
highest sampled surface along the path. The controller blends the old and new
placements and heights through the swing and weight transfer. Each decision
holds for the rest of its step. The 1 ms actuator updates and native contact
solves move the robot through joint torques, gravity and ground reactions.

The sensor samples at discrete points and times. A narrow obstacle between
rays or a change after the step begins can escape detection. These tests cover
fixed, wide, millimeter-height steps. The sensed inputs are geometric heights.
Friction estimation, stairs at human scale and lateral route planning are
future work.

## Held-out comparison

Only seed 73 was used during development. The three evaluation seeds were
chosen before running the frozen walking policy. A deterministic generator
builds the SDF treads. The robot receives the nominal gait and range readings.
Within each pair, the only SDF difference is the sensing switch.
Travel measures the advance of the whole-body center of mass in 26 s.
Overlap is the largest signed box penetration across both feet at any public
tick. Each deck carried an upward normal impulse and every sensed run ended
with over 2.9 s of continuous double support.

| Seed | Successive heights (mm) | Fixed / sensed travel (mm) | Fixed / sensed peak overlap (mm) | Adjusted targets |
| --- | --- | ---: | ---: | ---: |
| 127 | 0 → 8 → 3 → 0 | 724.6 / 727.6 | 0.485 / 0.478 | 6 of 8 |
| 701 | 0 → 5 → 6 → 0 | 722.7 / 727.0 | 0.509 / 0.483 | 4 of 8 |
| 2027 | 0 → 5 → 4 → 0 | 720.7 / 727.5 | 0.480 / 0.476 | 1 of 8 |

Across the 24 sensed placements the commanded lift above takeoff ranged from
52 to 60 mm. Eleven horizontal targets moved by 12 or 24 mm. Compared with
the fixed gait, the physical touchdown moved in the chosen direction eight
times and in the opposite direction three times. Mean absolute landing error
against each gait's own target was 6.8 mm fixed and 7.1 mm sensed. The result
demonstrates terrain-responsive walking. Landing accuracy has room to improve.

* On seed 701, step five, the right foot aimed 24 mm closer and landed
  29.6 mm closer. Its touchdown was within 0.3 mm of the selected target.
* On the first step of seed 127, from matching states, the right foot aimed
  12 mm farther. Its physical sole rose 8.0 mm higher and it landed 3.2 mm
  closer than the fixed gait. Its own target error was 3.4 mm, compared
  with 11.9 mm for the fixed gait.

The comparison uses the first load above 1 N following the longest unloaded
swing in each cycle. Foot position is the foot center in world X. Measured
sole rise is the increase in height of its lowest corner from liftoff to apex.
Each of the six simulations checked all 26,001 samples against reset, including
link poses and velocities, actuator commands, contact impulses and decisions.
A separate regression moved a tread up by 6 mm while paused and observed
the new height on the next placement.

Use `--benchmark` to report native public step time, including control and
sensing. On this shared Ryzen 9 9950X3D, across the three concurrent paired
trials, p95 was 0.93–0.96 ms fixed and 0.96–1.01 ms sensed. The option also
reports the eight step-start ticks individually since only those ticks sense
terrain. These timings exclude observation and replay writing.

[Per-step comparison data](sensed-footholds.json) · [Previous terrain experiments](terrain-walk.md)
