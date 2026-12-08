# Sliding sideways and tipping onto one edge

A 2 kg foot and 6 kg lower leg slide sideways at 0.40 m/s. The ankle motor is off. On the middle floor the trailing side carries **zero load** while the whole sole stays flat. Increasing friction further makes the foot roll onto the leading edge. Sliding stops after **8.03 mm**, but the leg keeps moving and the raised edge lands again at **328.13 ms**.

![Three gz-web-rs views at 140 ms with side loads, slip distance and reference curves](lateral-ankle.jpg)

[All 28 measurements](lateral-ankle.json) · [Rust solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/lateral.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/lateral_ankle/reference.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. From the simulator checkout, unpack the [three recordings](lateral-ankle-replays.tar.gz) and start the high-grip run.

```sh
mkdir -p lateral-view
tar -xzf docs/measurements/local-manipulation/lateral-ankle-replays.tar.gz -C lateral-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  lateral-view/roll/replay --server --replay --web-viewer 9002
```

[Open the viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the scene, press Shift+3 and F, then zoom out once. Scrub to 40 ms for grip, 174 ms for the greatest sampled lift and 328–330 ms for the return. Restart with `lateral-view/left/replay` for low grip or `lateral-view/right/replay` for the tipping limit.

The camera looks along the foot. The orange and cyan side gauges show left and right loads from 0 to 100 N. The yellow dot marks the center of pressure. The white ring tracks the combined center of mass. The lower tracks show accumulated slip from 0 to 60 mm and slip speed from 0 to 0.4 m/s. A white flash marks the returning edge.

## What changes with grip

| Floor friction | Slip distance | Reference stop | First 2 ms sample with grip | Peak edge lift |
|---|---:|---:|---:|---:|
| 0.16 | 50.968 mm | 254.842 ms | 256 ms | 0 mm |
| 0.280702 (limit) | 29.052 mm | 145.260 ms | 146 ms | 0 mm |
| 0.45 | 8.029 mm | 39.792 ms | 40 ms | 9.414 mm |

On a flat sole the stopping time is `|v|/(μg)` and distance is `v²/(2μg)`. The pressure center moves toward the leading edge by `μH`, where the combined center of mass has height `H = 213.75 mm`. The foot's half-width is `W = 60 mm`, so the last flat solution occurs at `μ = W/H`. When sliding ends, both sides again carry 39.24 N each in the two flat runs.

Above the limit, a flat solution would require the floor to pull downward. The solver releases the trailing side and solves the roll acceleration, contact load and friction together. The ankle transmits a roll moment because its free axis only permits pitch. Once the sliding speed reaches zero, the leading side becomes a fixed pivot. At the return, the opposite side takes a 0.98831 N·s normal impulse split equally between its two corners. The former pivot separates with zero impulse. The display shows continuous forces separately from that strike.

## Reproduce the checks

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example lateral_ankle > lateral_ankle.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example lateral_ankle
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib lateral_tests
```

The solver uses the exact flat solution and integrates a constrained roll on one edge. The independent calculation keeps both center-of-mass coordinates and roll, solves for contact forces using the inverse mass matrix, and integrates with steps of at most 20 µs. It solves the return impulse from the incoming contact velocity and verifies that the old pivot separates. A separate test checks angular momentum about the new pivot.

The runs cover both directions, a rotated high-grip case at 0.43 radians and public steps of 2, 1, 0.5 and 0.25 ms. Across 19,950 steps and 12 returns, maximum differences stayed below 9.79 × 10⁻¹⁶ m for slip, 5.26 × 10⁻¹³ N for corner load and 4.41 × 10⁻¹⁴ N·s for normal impact impulse. These measure agreement between two calculations of the same rigid-body model.

The opt-in `step_moving_ankle_plane` path accepts pure sideways sliding and roll for aligned boxes with centered anchors, a transverse ankle, no motor torque, downward gravity and a horizontal floor with zero bounce. The shank must stay clear. Mixed pitch and roll, sideways takeoff, and multiple strikes in a single step remain outside this mode. The 380 ms recording ends during the next rock. Ordinary robot stepping is unchanged.
