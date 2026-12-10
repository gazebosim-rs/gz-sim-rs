<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Walking and repeated foot impacts in Gazebo Rust 1.1.0

A 75 kg humanoid walked six alternating steps on level ground. Its center of
mass advanced 52.7 cm and ended 0.7 mm to the side of its starting line.
The robot kept both feet loaded for the final 2.575 seconds. Reset reproduced
the measured motion and joint commands at all 44,001 sample times.

![Six-step humanoid walk in gz-web-rs](walking-robot.jpg)

## Run the two examples

From a source checkout, choose a fresh output directory for the walk.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example walking_robot -- level-walk
cargo run --locked --release -p gz-sim-cli --example rocking_sequence > rocking.json
cargo test --locked --release -p gz-sim-cli --example walking_robot --example rocking_sequence
cargo test --locked --release -p gz-physics-rapier --lib recontact_tests
```

The installed [Linux CPU package](../../LOCAL_CPU_PACKAGE.md#walk-and-inspect-repeated-landings-in-110)
includes both executables. The walk writes the SDF, a summary, a trace sampled
every 50 ms and a native replay. The example registers the landing policy in
Rust after loading the SDF. Opening the SDF alone uses the ordinary solver settings.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on
8082. Run one replay server at a time. Stop it before reusing the same port.

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  level-walk/replay --server --replay --web-viewer 9002
```

[Open the viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
and press Play. Reset rewinds the recording. For the foot close-up, unpack
the [two recordings](rocking-sequence-replays.tar.xz) and reopen the same viewer.

```sh
tar -xJf docs/measurements/local-manipulation/rocking-sequence-replays.tar.xz
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  rocking-sequence-view/long_grip/replay --server --replay --web-viewer 9002
```

Use `mirrored` in place of `long_grip` to reverse lateral motion. Green marks
stationary corners. Pink ring area indicates the latest impact impulse and
yellow marks the center of pressure. The gauges magnify the edge heights
1,500 times. The actual links retain their physical dimensions.

## What kept the robot upright

The 31-link robot has a free base and 30 actuated axes. The Bevy posture
controller sets joint efforts from feedback at 1 ms intervals. It advances a
slow, seven-second step cycle. Reducing the ankle roll damping from 16 to 6
N·m·s/rad in this example suppressed alternating high angular speeds in swing.
The peak measured foot roll speed was 2.41 rad/s. Each foot cleared the
ground by at least 49 mm during swing. The greatest horizontal drift of a
supporting foot during single support was 0.88 mm.

`MultiFidelityBackend::refine_foot_landings` registers the soles and a fixed
plane. When an unloaded box corner is descending into the solver's linear
tolerance, the next ordinary step uses four coupled solves. Each receives
the same actuator command. Summed ground impulse covers the entire public
step. The final slice determines whether a pair remains loaded. This
prediction estimates corner motion using velocity and external acceleration.
A sudden motor-driven reversal can still arrive on the ordinary grid.

[Measured results and all six landings](walking-robot.json) compare three
runs from the same initial state. The fine reference held each public input
across four 250 µs advances for the entire walk. Each landing starts at the
first millisecond with more than 0.001 N·s after swing. The table gives mean
absolute errors against the fine run over the six corresponding windows.
The single-tick comparison uses impulses recorded to 0.0001 N·s.

| Contact schedule | First 1 ms error (N·s) | First 50 ms error (N·s) | p95 public step (ms) |
|---|---:|---:|---:|
| Ordinary | 0.0458 | 0.5852 | 1.001 |
| Refine on approach | 0.0172 | 0.3851 | 0.986 |
| Four solves throughout | Reference | Reference | 3.704 |

All six landings used four solves. Only 428 of 44,000 ticks needed refinement.
The 50 ms error decreased at every landing. Both schedules landed within one
tick of the fine run. Timing covers one local run per configuration on a
shared machine. The small p95 difference between ordinary and selective
stepping is inconclusive.

The vertical momentum discrepancy was 0.346 N·s over about 32,373 N·s
of ground impulse. Finite contact compliance allowed up to 4.29 mm of
sole penetration. This is a level, slow walking demonstration. Uneven
terrain, faster gaits and changing traction require separate qualification.

## What the analytical comparison checks

![Foot rocking from edge to edge in gz-web-rs](rocking-sequence.jpg)

A separate passive hinge joins a 2 kg foot to a 3 kg shank. The foot
slides at an initial velocity of (0.7, 0.3, 0) m/s with friction coefficient
0.55 and zero restitution. `track_rocking_ankle` enables this isolated
solver on the ordinary Bevy clock. One 200 ms step contains all five
landings. Each impact unloads the previous edge and sets the next pivot.

| Return | Time (ms) | Normal impulse (N·s) |
|---:|---:|---:|
| 1 | 116.423 | 0.06861 |
| 2 | 139.949 | 0.05849 |
| 3 | 160.794 | 0.04961 |
| 4 | 179.308 | 0.04187 |
| 5 | 195.770 | 0.03517 |

The reference independently projects momentum onto the two motions allowed
at each new pivot. It integrates the motion between strikes numerically.
Across five orientations and directions, the largest discrepancies were
1.36 × 10⁻¹² s in time and 2.81 × 10⁻¹² N·s in normal impulse.
The final positions agreed within 2.28 × 10⁻¹⁴ m. A separate upright case
checks a closed-form angular momentum solution. The powered humanoid uses
a numerical contact solver and the continuous fine run as its comparison.

The isolated method requires sticking on the arriving edge and separation
on the departing edge. It rejects loss of grip, unsupported topology,
unresolved motion and more than 64 impacts before publishing any partial
state. The older single-impact method retains its one-impact contract.
