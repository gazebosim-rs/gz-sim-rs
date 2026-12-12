<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Walking on uneven ground in Gazebo Rust 1.2.0

A 75 kg humanoid finished all six courses on both feet. The largest measured
overlap was **0.541 mm** on the ridge. The level walk covered 53.5 cm in 20 s,
up from [52.7 cm in 44 s](walking-robot.md). Including the two-second hold,
mean forward speed rose from 1.20 to 2.68 cm/s. This is a slow, controlled
walk. The robot takes the same route on each course and uses feedback during
the step. It has no terrain map or autonomous foothold planner.

![Six native replays in gz-web-rs at 7.75 seconds](terrain-walk.jpg)

The subsequent [sensed foothold example](sensed-footholds.md) compares fixed
and terrain-responsive foot placements on independently generated steps.

## Run and replay

Choose a fresh directory. Remove `--course push` to produce all six directories.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- courses --course push --benchmark
cat courses/push/result.json
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- courses/push/replay --server --replay --web-viewer 9002
```

With the separate frontend running, [open gz-web-rs and press Play](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F).
At 7.75 s the pushed robot has already made its recovery landing.
The [installed package](../../LOCAL_CPU_PACKAGE.md#walk-over-uneven-ground-in-120)
provides `./bin/terrain_walk` and `./bin/gz-sim-rs` for the same commands.
Use the example to reproduce the contact settings and runtime floor edit.
The SDF alone describes the initial world, controller and any scheduled push.

## Measured limits

Each course uses six alternating 95 mm nominal placements, right first.
The Bevy posture controller drives 30 joints on 31 dynamic links. The torso
and feet move under gravity, joint efforts and contact forces. The only pose
edit moves the fixed platform in the drop case. Center-of-mass travel is
measured relative to the initial position. Side offset is signed world Y.
The last column counts uninterrupted milliseconds with both feet loaded at
the end. [Full measurements](terrain-walk.json) include every step and support.

| Course | Travel (mm) | Side offset (mm) | Max overlap (mm) | Refined ticks | Final double support (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| level | 535.3 | +2.41 | 0.4635 | 123 | 2913 |
| ridge | 548.3 | +0.14 | 0.5407 | 493 | 2918 |
| steps | 529.1 | +4.72 | 0.3519 | 721 | 2017 |
| traction | 515.2 | +18.56 | 0.4492 | 526 | 2897 |
| push | 533.5 | −0.48 | 0.5078 | 139 | 2910 |
| drop | 535.1 | +2.68 | 0.4644 | 124 | 2914 |

* The ridge rises 8 mm in 180 mm and descends the same distance, about
  2.54° on each face. The steps change height from 0 to 5, 2 and 0 mm.
* The blue strip spans x = 0.16 to 0.45 m. The minimum combination of the
  0.5 sole and the 0.8, 0.18 and 0.8 decks gives 0.5, 0.18 and 0.5.
  The accumulated tangential travel on the blue strip was 171.7 mm.
  This sums the speed of the current contact witness on each foot at each
  deck above 50 N mean vertical normal load, multiplied by 1 ms. It can
  include rocking and simultaneous contacts. It differs from net foot drift.
  An exploratory 0.075 strip ended 82 mm off line, outside the 50 mm limit.
* A −120 N lateral chest force from 7.50 to 7.58 s delivers −9.6 N·s.
  The three controls below match through 7.50 s. Switching off only
  `recovery_landing` in the push program leaves the robot upright but
  increases its peak tilt and lateral error. First impact can precede
  further unloading and recontact.
* At 7.50 s the platform drops 5 mm. Both feet unload at 7.501 s. The left
  regains support at 7.519 s. This 18 ms interval falls between replay frames.
  See `support_loss_ms` and `support_return_ms` in the drop result.

| Third right-foot landing | First load (ms) | Vertical normal impulse (N·s) | Peak chest tilt (rad) | Final Y (mm) |
| --- | ---: | ---: | ---: | ---: |
| Level | 8088 | 0.09158 | 0.0608 | +2.41 |
| Push, recovery enabled | 7602 | 0.25936 | 0.0708 | −0.48 |
| Same push, recovery disabled | 7914 | 0.36465 | 0.1309 | +29.28 |

## How the contacts are measured

The default walking period stays at 7,000 ms. `step_ms="3000"` shortens the
continuous target trajectory while retaining one controller update per
millisecond. The optional `support_link` names a static, level starting box
with its top at z = 0 under both soles. Each terrain pair consists of two
centered boxes. The local backend uses 0.1 mm linear slop and a 240 Hz
static contact spring. It takes four coupled substeps on predicted approach
to an unloaded support and one otherwise. Forces and actuator commands stay
fixed within the tick. Known force and torque enter the approach estimate.
The upcoming constraint accelerations can still cause unpredicted impacts.

The recorder measures the shortest gap across all decks per foot.
For overlap it clips the box faces along the separating axis and takes the
deepest witness. For separated features it measures Euclidean distance.
`sole_clearance_m` is signed, with negative values inside the surface.
The legacy `toe_clearance_m` and `heel_clearance_m` fields give heights
relative to z = 0. Pair arrays use left then right. Deck rows follow increasing
x. A loaded foot exceeds 0.001 N·s of upward normal impulse in the public
tick. Inclined-deck normal impulses exclude vertical components of friction.

The acceptance check examines 20,001 samples per course and verifies link
poses and velocities, joint states, commands, contacts and grid selection on
reset. Each swing must last at least 400 ms, clear 15 mm, advance 40 mm and
keep the opposite foot loaded at least 90% of that time. Each deck must
carry load. The torso must stay within 0.65 rad of upright, overlap below
1 mm and forward travel at least 0.4 m. End speed must be at most 0.05 m/s
with at least one second of double support. Limits apply at public ticks.
The replay and trace retain every 50th sample. Independent projections and
closest-feature checks on all 4,812 recorded feet agreed within 2 × 10⁻¹⁴ m.
A separate mass-weighted check reconstructed the center of mass in all
2,406 recorded poses.

## Analytical checks and cost

```sh
cargo test --locked --release -p gz-physics-multifidelity --test terrain_contacts -- --nocapture
cargo test --locked --release -p gz-sim-scene --test walk_heading
cargo test --locked --release -p gz-sim-cli --example walking_robot --example terrain_walk
```

For a 2 kg block on an incline of angle θ, the normal impulse over time t
is mg cos(θ)t. Downslope acceleration while sliding is g(sin(θ) − μ cos(θ)).
The expected displacement is ut + at²/2 and final speed is u + at. The grip
case starts at rest with tan(θ) below μ. Over 200 ms, flat and 0.12 rad
slides at μ = 0.18 and the stationary 0.12 rad control at μ = 0.8 had
maximum absolute errors of 8.8 × 10⁻⁸ N·s, 8.0 × 10⁻⁹ m/s and 0.044 mm.
These equations check the isolated contact law. The humanoid results are
empirical and bounded by the cases above.

The release-profile benchmark ran the six courses sequentially on logical CPU
5 of an AMD Ryzen 9 9950X3D on a shared host. Each row includes all 20,000
first-pass calls to `step_exact(1)`, including Bevy control and the solver.
It excludes monitoring, file output, the external floor edit and reset.
Times vary with host load. The faster gait refers to simulated movement.
Some individual ticks cost more than 1 ms on this host.

| Course | p50 (µs) | p95 (µs) | p99 (µs) | Total (s) |
| --- | ---: | ---: | ---: | ---: |
| level | 611 | 838 | 943 | 13.10 |
| ridge | 573 | 806 | 2276 | 12.60 |
| steps | 569 | 759 | 2282 | 12.69 |
| traction | 563 | 613 | 2229 | 12.21 |
| push | 547 | 578 | 610 | 11.22 |
| drop | 543 | 552 | 590 | 11.07 |
