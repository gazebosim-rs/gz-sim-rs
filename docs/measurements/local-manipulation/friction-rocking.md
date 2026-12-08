# When does a rocking foot slide?

The same motor commands move a 2 kg foot and a 6 kg lower leg on three floors. On the slick floor the foot slides almost 5 cm. On the middle floor it grips during the first push, slips as the foot rocks, then catches again at each landing. On the highest-friction floor the planted part of the foot stays still even as the ankle moves.

![Two gz-web-rs views, grip and slip timelines and cumulative sliding distance compared with the independent calculation](friction-rocking.jpg)

[Measurements for all 12 runs](friction-rocking.json) · [Rust friction solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/traction.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/friction_rocking/traction.rs)

| Floor coefficient | First push | Four return impacts | Total sliding distance | Independent calculation | Energy lost to sliding |
|---:|---|---|---:|---:|---:|
| 0.22 | Slides | Slides at each impact | 49.717 mm | 49.717 mm | 542.099 mJ |
| 0.40 | Grips | Regains grip at each impact | 3.225 mm | 3.225 mm | 10.681 mJ |
| 1.20 | Grips | Keeps grip throughout | 0 mm | 0 mm | 0 mJ |

The table uses 2 ms steps over 390 ms. Distance adds travel in both directions. Energy lost in the instantaneous impacts is counted separately. On the middle floor the first slip appears in the 56.25 ms sample of the finest run. The heel lands at 83.4505 ms, arresting that slip. The next three returns occur at 182.2890, 281.9247 and 384.0174 ms.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. From the simulator checkout, unpack the [two recordings](friction-rocking-replays.tar.gz) and serve one at a time.

```sh
mkdir -p friction-view
tar -xzf docs/measurements/local-manipulation/friction-rocking-replays.tar.gz -C friction-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  friction-view/slide/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the scene, press Shift+3 and F, then zoom out one step. Scrub from 16 to 18 ms to see the first stop and from 40 to 42 ms to see sliding resume. Restart with `friction-view/grip/replay` for the same commands on the high-friction floor.

The top horizontal gauge measures signed slip speed up to ±400 mm/s. The lower gauge shows signed friction as a fraction of the available force. Teal marks grip and orange marks sliding. The vertical gauges show heel and toe clearance from 0 to 3 mm. The yellow dot marks the center of pressure. The recordings show 196 states each, including the initial state.

## Reproduce the comparison

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example friction_rocking > friction_rocking.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example friction_rocking
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib traction_tests
```

The ankle applies +5 N·m for 8 ms and −5 N·m for 8 ms, then coasts to 40 ms. Each subsequent cycle starts with 12 N·m for 16 ms and coasts for 34 ms. The first three cycles then apply −7 N·m for 50 ms. Torque signs reverse on alternate cycles. There is no repositioning between strikes.

At the initial upright pose, a fixed sole makes the shank rotate about the ankle. With leg mass `m`, ankle offset `b`, pitch inertia about the leg center `I`, and torque `τ`, the required horizontal force has magnitude `m b |τ| / (I + m b²)`. Dividing by the total weight gives the initial minimum grip coefficient **0.263766**. As the leg moves, load and acceleration change. The solver recomputes grip at the current pose.

The solver uses the two pitch angles and horizontal center of mass. For horizontal force `T`, normal load is `N₀ + c T` and slip acceleration is `a₀ + D T`. At zero slip it tries `T = −a₀ / D`. If that force fits inside the Coulomb limit, the contact grips. Otherwise, for slip direction `s`, it solves `T = −s μ N₀ / (1 + s μ c)`. This includes the change in normal load caused by friction. A stop can move the center of pressure far enough to lift an edge. The solver checks the loads again at the stop and integrates the remainder of the step.

The independent model uses six body coordinates and imposes the ankle and ground constraints directly. It solves the forces and impact impulses analytically at each state, then integrates motion using steps of at most 20 µs. The public solver ran at 2, 1, 0.5 and 0.25 ms. All **8,775** end-of-step grip decisions and **48** return-impact decisions agreed. Maximum differences were below 1.60 × 10⁻¹⁴ m in accumulated slip, 5.44 × 10⁻¹² N in horizontal force and 1.22 × 10⁻¹² N·s in horizontal landing impulse. These differences measure numerical agreement for the same idealized model.

## Scope

The opt-in `step_moving_ankle_plane` path uses one coefficient for static and sliding friction. Sustained friction requires forward and backward motion in a vertical plane, a transverse hinge, a horizontal floor, downward gravity and no bounce. A supported step may contain one return. The [airborne example](airborne-ankle.md) adds full liftoff and landing. Lateral rocking remains open. Ordinary robot stepping is unchanged.

`MovingAnkleStep` reports friction at impact. Its `support` field reports the continuous friction impulse, end force, slip velocity, grip state, sliding loss and distance. The ankle's mean force includes both contributions. The normal reaction query stays vertical.
