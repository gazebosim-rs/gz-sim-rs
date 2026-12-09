# From a flat slide to a tipping foot

At **43.094 ms**, one side of the foot loses its load. The two corners on the other side keep sliding while the unloaded side lifts. The previous [free ankle example](free-ankle-slide.md) stopped at that instant. This example uses the rest of the same tick and continues to 64 ms, when the gap reaches **0.0683 mm**. A faster slide on a grippier floor produces a 0.6163 mm gap.

![End and overhead views of two sliding feet, with measured clearance and loads against an independent solution](tipping-ankle.jpg)

## Run the comparison

From the simulator checkout, run the Rust example on the Bevy schedule and run its tests.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example tipping_ankle > tipping.json
cargo test --locked --release -p gz-sim-cli --example tipping_ankle
cargo test --locked --release -p gz-physics-rapier --lib
```

The [summary](tipping-ankle.json) lists the measured and reference event times and lift heights for each run. The full output also includes forces, impulses and poses at every step. The example exits with an error if a comparison fails.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [four recordings](tipping-ankle-replays.tar.gz) and serve the original slide.

```sh
mkdir -p tipping-view
tar -xzf docs/measurements/local-manipulation/tipping-ankle-replays.tar.gz -C tipping-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  tipping-view/front/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F), click the scene and use the keys below. Restart the server with the chosen folder in place of `front`. The bodies move at their physical scale. The separate clearance gauges magnify the gap 325 times.

| Folder | View | Motion |
|---|---|---|
| `front` | 1 then F | Original slide, looking along the foot |
| `plan` | 7 then F | Same run from above |
| `mirror` | 1 then F | Faster slide toward the opposite side |
| `compare` | 7 then F | Faster slide from above |

## What changes within a step

The 2 kg foot and 6 kg lower leg move together initially. The ankle is unpowered. Each sliding corner has its own friction direction. In the original run the velocity is 0.7 m/s forward and 0.3 m/s sideways, with friction coefficient 0.55. The 8 ms step from 40 to 48 ms contains 3.094 ms of flat sliding and 4.906 ms of sliding on the edge. Position, velocity and spin are continuous. There is no impact impulse at lift.

| Run | First edge | End time | Raised side | Loads at the two supporting corners at the end |
|---|---:|---:|---:|---:|
| Original | 43.093536 ms | 64 ms | 68.300 µm | 31.704 and 37.629 N |
| Rotated, friction 0.48 | 61.930713 ms | 72 ms | 7.325 µm | 30.976 and 35.381 N |
| Faster, friction 0.67 | 1.307879 ms | 64 ms | 616.258 µm | 26.750 and 35.621 N |

The faster run starts at 0.9 m/s forward and 0.4 m/s sideways. Mirroring either launch swaps the supporting side. Two controls stay flat, including the case with the hinge at the lower leg's mass center.

Call `step_tipping_ankle` for the full interval. The returned `edge_time_s` is relative to the start of that call. A change exactly at the right endpoint belongs to the following call at time zero. The example's trial-level time is measured from launch. The end loads on the raised corners are zero, while the impulses still include the load they carried before lifting. The mean hinge force includes both parts of the step. To stop at the flat boundary for inspection, use `step_free_ankle_slide` instead.

## Independent checks

The solver uses the articulated mass matrix to compute how a unit force at either endpoint accelerates both. Each force combines the upward normal and Coulomb friction opposing the local slip. Solving two simultaneous equations sets the normal acceleration of each endpoint to zero, including the acceleration due to rotation. The edge midpoint can move sideways and forward. The foot can turn and roll, and the shank can pitch at the hinge. The solver integrates forces and frictional work on the same time grid as motion.

The independent reference projects the equations of motion onto five allowed velocities and two constrained directions. It solves a seven-equation system for accelerations and reactions using steps of at most 20 µs. The public example checks lateral edges at 0.5, 1, 2 and 8 ms. Backend tests also start on each of the four edges, compare a split and unsplit transition and verify that rejected steps preserve the previous reactions.

Across 32 trials and 1,885 steps there were 24 transitions. The largest differences from the reference were 1.63 × 10⁻¹³ s in transition time, 3.01 × 10⁻¹⁵ m in corner clearance and 4.21 × 10⁻⁹ N in normal force. This comparison checks the numerical solution of the model.

The new method requires continued sliding at both loaded endpoints. A return strike, sticking or loss of an endpoint requires another contact mode. The solver rejects such intervals before committing either body. The ordinary robot step is unchanged.
