# Wheel slip, steering and braking on mixed surfaces

A stock differential-drive robot turned **48.9°** during a straight command when only its left wheel ran on ice. The optional slip limiter reduced that to **9.1°** and cut sliding under the left wheel from 1.067 to 0.279 m. It also reduced axle travel from 1.164 to 0.549 m. With both wheels on dry ground, turning on the limiter reproduced the entire ordinary trace. [All 52 trials](traction-course.json)

[![Two top-down gz-web-rs views at 6.5 seconds show the robot’s final heading on a split surface](traction-course.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11591%2F)

[Watch the ordinary robot](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11592%2F) · [Watch the robot with the limiter](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11591%2F)

| Phase | What became runnable | Measured result |
|---:|---|---|
| 37 | Place the upstream two-wheel drive and free ball caster on four flush, finite tiles with distinct friction. | On dry ground the axle traveled 1.500 m. It stopped 491 ms after braking. |
| 38 | Read wheel contact load and slip at the solver’s actual contact witnesses. Weight each point by its upward impulse. | Ice on both sides produced 1.473 and 1.465 m of loaded sliding. The wheels on a stand carried zero ground impulse and measured zero loaded slip. |
| 39 | Compare the 50 Hz wheel encoders to the world position of the axle at matching simulation times. | The largest position discrepancy was 0.39 mm dry, 1.255 m on ice and 1.497 m on the stand. |
| 40 | Apply left-only and right-only ice to the same straight drive. | Ordinary final heading changed from +48.91° to −48.97°. The wheel on the dry side accumulated under 0.1 mm of slip. |
| 41 | Use the last committed wheel slip and forward speed to limit the next drive command. | Left-only ice gave a 9.10° final heading and 0.135 m peak encoder error. Dry and stand runs were byte-identical to the ordinary runs. |
| 42 | Drive backward and then test a separate forward-to-turn command on the split surface. | In reverse the heading magnitude fell from 8.92° to 2.75°. In the turn, left-wheel slip fell from 2.154 to 1.671 m. Steering and forward progress still depend on available traction. |
| 43 | Transfer weight from low to high friction while the wheels are spinning. | With the limiter both wheels had first loaded dry ground by 2.461 s. Peak encoder error fell from 0.796 to 0.114 m. |
| 44 | Cross from dry ground onto ice and brake. | Both wheels first loaded ice at 1.929 s. They entered braking at nearly 0.5 m/s, traveled another 1.310 m in the 3 s observation window and still had not stopped. The limiter forwards a zero-speed command immediately. |
| 45 | Run two 0.5 ms native solves per external millisecond and integrate the two contact impulses. | Across eight matched comparisons, final axle displacement differed by at most 0.839 mm and loaded wheel slip path by at most 1.702 mm from the 1 ms runs. |
| 46 | Reset after a run, repeat the inputs and vary Bevy’s worker count. | The split and transition trials reproduced every observation after reset and both native replay files across one and eight threads. |

The chassis, joint geometry, caster and drive parameters come from the upstream model. The course changes the world name, removes the directional light for the viewer and replaces the ground. “Ice” is a test material with friction coefficient 0.008. Dry tiles use 1.0, and the stock wheel materials use the local engine’s default. The dry-to-ice seam is at world X = 1.15 m. For the reverse material transition the seam is at 0.64 m so the spinning wheels can reach it during the command. The robot settles for 0.5 s, drives for 3 s and receives a brake command for the last 3 s. A measured stop requires 100 consecutive milliseconds under 0.01 m/s. [Original robot and native Gazebo baseline](wheeled-robot.md)

Every millisecond the example combines the wheel center’s linear velocity with the angular velocity at each loaded contact point and removes the component normal to the stationary tile. The limiter acts when a wheel carries over 0.0001 N·s with tangential speed above 0.06 m/s. It caps requested translation at 0.04 m/s above the measured forward speed in the requested direction, scaling both translation and rotation together. This controller uses simulator contact and velocity measurements. A physical robot would need equivalent state estimates.

## Reproduce and inspect

Use a fresh output directory for each command. The installed executable also accepts `--motion reverse`, `--motion turn`, `--half-step`, `--verify-reset` and `--threads 8`. The JSONL trace records every public millisecond. The independent Rust checker integrates the slipping and braking distances and compares both wheel visuals to the measured axle every 50 ms.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example traction_course -- target/wheels --surface left-ice --governor --verify-reset
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml --bin traction_trace -- target/wheels
target/release/gz-sim-rs --server --replay --web-viewer 11591 target/wheels/replay
```

The 52 native runs cover seven surfaces, three command sequences and the limiter on and off, eight finer-clock runs and two eight-thread reset trials. Their 338,052 public observations and 6,812 archived frames passed the independent audit. Chromium played both split-surface recordings through 6.5 s and rewound them, checking 2,096 displayed poses and shapes. The portable archive contains all 42 ordinary-clock combinations plus their SDFs and outcomes. Select a directory such as `traction-course/ice-to-dry-forward-limited/replay` and pass it to the replay server. [Portable recordings](traction-course.tar.xz) · [Measured outcomes and trace digests](traction-course.json)

## Verification

All six Rust example regressions and strict Clippy passed. Focused coverage of the installed course reached 293/296 executable lines (98.99%) and 598/620 mapped regions (96.45%). The independent Rust trace and replay checker reached 88/88 executable lines and 187/190 regions. It rejected missing wheels, duplicate wheels, incorrect recorded positions, broken clocks and corrupt load histories.
