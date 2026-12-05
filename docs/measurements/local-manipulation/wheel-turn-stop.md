<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Turn and brake on an unexpected patch of ice

The stock differential-drive robot began turning at 1.700 s. On the default course its right wheel reached ice at 1.768 s and its left wheel followed at 1.775 s. It detected sustained sliding and commanded both wheels to stop at 1.862 s. The axle traveled another 2.286 m before settling. The same controller completed its planned turn on a dry floor. [Default SDF](../../../examples/worlds/local_wheel_turn_stop.sdf) · [Installed instructions](../../LOCAL_CPU_PACKAGE.md)

| Measured quantity on the default course | 1 ms simulation | Continuous 0.25 ms simulation |
|---|---:|---:|
| Distance traveled after braking | 2.2863 m | 2.2773 m |
| Chassis heading at rest | 97.73° | 98.18° |
| Loaded sliding distance, left wheel | 2.1003 m | 2.0965 m |
| Loaded sliding distance, right wheel | 2.9795 m | 2.9678 m |
| First sustained rest, simulation time | 18.752 s | 18.761 s |
| p95 cost per external millisecond while braking | 32.3 µs | 111.9 µs |

Both worlds use the same initial SDF and receive the same external command every millisecond. The fine world advances physics and its stock motor four times per command. Each timing includes command submission, native solves, and contact observation on a Ryzen 9 9950X3D using a release build with one Bevy thread. Frame export and file writes are outside the timed interval. Both percentiles cover the same interval from the brake until the later stop.

The controller has no surface map. During a turn it brakes after 20 consecutive milliseconds with a loaded wheel sliding faster than 0.22 m/s. Otherwise it brakes at 3.500 s. The look at the wheel's ground-contact speed uses simulator measurements. A stop requires 200 consecutive milliseconds with axle speed below 5 mm/s and chassis rotation below 0.01 rad/s. Sliding distance integrates each wheel's tangential contact speed over native timesteps. [Rust controller and measurements](../../../crates/gz-sim-cli/examples/traction_course/turn_stop.rs)

| Control or adverse case | Observed result with the 1 ms clock |
|---|---|
| Both surfaces dry, same seam and steering | The crossing caused no false brake. The robot took 0.1053 m to stop after its scheduled command. |
| Ice begins at 1.28 m | Only the outside wheel reached ice. The slip brake moved to 2.201 s and the robot took 1.7445 m to stop. |
| Ice begins at 1.35 m | The outside wheel reached ice but sliding stayed below the trigger until the scheduled brake. The stopping distance was 1.1124 m. |

## Run and watch

Use a fresh directory for each trial. The installed commands write the native scene, both millisecond journals, individual step timings, the result and the two gz-web-rs replays.

```sh
./bin/traction_course wheel --verify-reset turn-stop
./bin/traction_course wheel-dry --surface dry turn-stop
./bin/traction_course wheel-split turn-stop --seam-x 1.28
./bin/gz-sim-rs --server --replay --web-viewer 9002 wheel/replay
```

Open the replay and press Play. For the overhead view, select the chassis visual, move the pointer over the viewport and press **7**, then **F**. Use `wheel/fine-replay` to watch the fine simulation. The portable archive contains both measured recordings. [Download both recordings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.1/wheel-turn-stop-replay.tar.zst) · [View the robot on ice](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.1/wheel-turn-stop.jpg) · [Open locally served replay on port 9002](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

From a checkout, generate the same output and independently recalculate the command timing, stop, heading, wheel slip and percentiles from the journals.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example traction_course -- wheel --verify-reset turn-stop
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml --bin turn_stop_trace -- wheel
```
