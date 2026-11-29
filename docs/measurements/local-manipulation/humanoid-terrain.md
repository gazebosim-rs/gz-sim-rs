<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# A humanoid walking onto a raised deck

The 30-axis humanoid took four alternating steps from the level floor onto a 5 mm deck and stood on it for the remainder of a 30-second trial. The right and left soles first carried load on the deck at 4.711 and 11.756 seconds. At the end, their rear corners cleared its leading edge by 19.9 and 159.3 mm respectively. All actuators used the ordinary posture controller, and the robot remained dynamic on every advancing solve. [Measured reports, touchdown impulses and recording hashes](humanoid-terrain.json)

## A measured clearance range

The deck starts at world X = 0.160 m. It extends 1.2 m along the direction of travel and 1 m across. At zero rise the original floor is the only support. Every case uses the same 95 mm stride command, inertias, collisions, friction, controller and 1 ms stepping interval. This is a single upward edge. The gaps between the measured heights leave the exact failure boundary unresolved.

| Rise | Verified landings | First fall | Longest stance-foot drift during a verified swing | Largest joint-limit overshoot |
|---:|---:|---:|---:|---:|
| Level | 4 | None | 0.877 mm | 0 rad |
| 2 mm | 4 | None | 0.758 mm | 0 rad |
| 5 mm | 4 | None | 1.445 mm | 0 rad |
| 10 mm | 4 | None | 1.115 mm | 0 rad |
| 15 mm | 2 | 14.869 s | 1.010 mm | 0.00000053 rad |
| 20 mm | 1 | 6.164 s | 0.758 mm | 0.000340 rad |
| 30 mm | 1 | 5.770 s | 0.758 mm | 0.003735 rad |
| 40 mm | 1 | 5.645 s | 0.758 mm | 0.000193 rad |

A landing requires at least 500 consecutive milliseconds with under 1 N at the swing foot, over 100 N at the stance foot and under 1 N on other links, immediately followed by renewed swing-foot load over 1 N. A break in single support resets the qualifying clock. Stance-foot drift is the largest horizontal center displacement from the start of the longest such interval during each planned swing. The full-trial slip path in the JSON integrates the load-weighted horizontal speed of sole material at each bearing point, including both double support and touchdown. The slip path can accumulate back-and-forth motion throughout the trial.

The fall clock records the first pelvis height below 0.62 m, chest tilt above 0.60 rad, or combined upward reaction over 1 N on other links. A successful trial requires every planned landing, both soles past the edge and loaded on the intended surface, and 500 ms of final double support above 10 N per foot with chest tilt below 0.15 rad and mass-center speed under 0.05 m/s. The 5 mm crossing finished with 2.708 s of uninterrupted terminal balance. The geometric `crossed` field alone can also be true for a fallen robot whose feet finish on the deck. The `recovered` field includes the fall and settling checks.

## Individual contact measurements

Each time in the table is the end of the first public solve carrying over 1 N on the returning swing foot. The 5 mm sole first lands on the deck itself at all four touchdowns. Each impulse is the upward normal impulse on that foot across that 1 ms interval.

| Swing | Level touchdown | Level impulse | 5 mm touchdown | 5 mm impulse |
|---|---:|---:|---:|---:|
| Right | 4.741 s | 0.35379 N·s | 4.711 s | 0.10336 N·s |
| Left | 11.750 s | 0.22316 N·s | 11.756 s | 0.09700 N·s |
| Right | 18.737 s | 0.06879 N·s | 18.679 s | 0.02786 N·s |
| Left | 25.739 s | 0.48410 N·s | 25.745 s | 0.02206 N·s |

The final level-floor vertical reactions were 351.5 and 384.3 N on the left and right foot. On the 5 mm deck they were 337.2 and 398.5 N. Every output file for that trial reproduced byte for byte with one and eight Bevy threads. Reset restored the original robot, control state and supports. Replaying the first 16.5 seconds reproduced poses, velocities, foot reactions, slip speed and joint-limit measurements at five cuts through takeoff and landing.

## Run the course

From the installed local CPU preview, choose fresh output directories under an existing parent. The default run takes 30,000 public steps. The result field `dynamic_solves` counts advancing public updates with a dynamic owner. With two native substeps per update, that same 30-second trial performs 60,000 native solves. Use `--push-n` for a signed force at the chest along world Y and `--push-at` and `--push-ticks` to specify its start and length in 1 ms ticks.

```sh
./bin/humanoid_terrain terrain-level --height-mm 0
./bin/humanoid_terrain terrain-5mm --height-mm 5
./bin/humanoid_terrain terrain-15mm --height-mm 15
./bin/gz-sim-rs --server --replay --web-viewer 11571 terrain-5mm/replay
```

| Option | Default | Meaning |
|---|---:|---|
| `OUTPUT` | Required | New directory under an existing parent |
| `--height-mm` | 5 | Integer deck rise from 0 to 80 mm |
| `--push-n` | 0 | Signed finite chest force along world Y in newtons |
| `--push-at` | 3380 | First public tick of the applied force |
| `--push-ticks` | 80 | Number of 1 ms ticks under load. A nonzero force must fit completely inside the trial |
| `--steps` | 4 | Number of planned alternating placements, from 1 to 16 |
| `--ticks` | 30000 | Number of 1 ms public steps, from 1 to 120000 |
| `--threads` | 1 | Size of the Bevy compute pool, from 1 to 64 |
| `--continuous` | Off | Pin the articulated robot to the dynamic tier |
| `--reference-substeps` | 1 | Native solves per public tick, either 1, 2 or 4. Values above one require `--continuous` and retain the 1 ms actuator update |

Each directory contains the authored `world.sdf`, a trace for every public tick in `trace.jsonl`, the qualification summary in `result.json`, and the observed gz-web-rs archive in `replay/`. In a source checkout, build the installed example using `RUSTC_WRAPPER= cargo build --locked --release --no-default-features -p gz-sim-cli --example humanoid_terrain`. The executable is under `target/release/examples/`. [Watch the six recordings in gz-web-rs](humanoid-terrain-view.md) · [Local CPU preview](../../LOCAL_CPU_MVP.md)
