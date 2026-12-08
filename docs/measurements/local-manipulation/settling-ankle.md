# How a rocking foot comes to rest

The sole stops sliding after 8.029 mm, but the leg keeps rocking. The left and right edges land in turn. Each impact delivers 89.27% of the preceding normal impulse. The assembly settles **2.511043 s** after launch. All four corners then carry 19.62 N each.

![Flat slide and mirrored rocking feet in gz-web-rs with edge height and energy](settling-ankle.jpg)

[Measurements for 31 runs](settling-ankle.json) · [Sequence report](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/sequence.rs) · [Settling equations](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/settle.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/settling_ankle/train.rs)

## Run the examples

From the simulator checkout, save the measured trajectories and run their checks.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example settling_ankle > settling.json
cargo run --locked --release -p gz-sim-cli --example airborne_ankle -- --sequence > powered.json
cargo test --locked --release -p gz-sim-cli --example settling_ankle --example airborne_ankle
cargo test --locked --release -p gz-physics-rapier --lib
```

The first command runs the local physics step on the Bevy schedule. The second compares powered launches on three clocks with the [airborne model](airborne-ankle.md). Both emit SI measurements and fail if the motion or contact forces disagree with the reference.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [seven recordings](settling-ankle-replays.tar.gz) and serve the rightward push.

```sh
mkdir -p settling-view
tar -xzf docs/measurements/local-manipulation/settling-ankle-replays.tar.gz -C settling-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  settling-view/rock/replay --server --replay --web-viewer 9002
```

[Open the viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the scene, press Shift+3 and F, then zoom out once. Restart with the desired folder in place of `rock`. The side gauges show loads, the yellow marker tracks the pressure center, and the lower track shows energy above rest. The upper track measures slip in the side views and minimum clearance in the powered view.

| Folder | What to look for |
|---|---|
| `control` | Low grip keeps the sole flat. The foot slides 50.968 mm. |
| `rock` | The first raised side lands at 328.126 ms. The initial 640 mJ divides into 322.278 mJ of sliding loss and 317.722 mJ of impact loss. |
| `reverse` | The same launch in the opposite direction exchanges the two sides. |
| `yaw` | Rotating the entire setup by 0.43 radians preserves the timing. |
| `coarse` | A 200 ms step from 2.4 to 2.6 s contains 12 individually reported strikes and the rest of the series. |
| `restart` | An opposite push at 2.8 s starts a second slide. The same bodies settle again at 5.311043 s. |
| `powered` | The motor reverses at 30 ms, switches off at 42 ms, and two strikes follow before 100 ms. |

## Multiple strikes in one step

![Corner loads and shrinking impact sequence over one 200 ms interval](settling-ankle-coarse.jpg)

The new `step_moving_ankle_sequence` method advances both links once per command interval and reports each resolved strike in time order. `support` integrates smooth loads. `tail` sums the remaining jumps only. `total_ground_impulse_ns` and `corner_impulses_ns` include all three contributions. The average ankle force uses both bodies' changes in relative momentum and the complete ground impulse. The total strike loss includes the remaining jumps. Add the sliding loss once to recover the total dissipated energy.

The 2, 10, 50 and 200 ms runs agree on when the foot settles. The number of explicit strikes differs because the remaining series must fit inside the current step. In the rightward 0.40 m/s run the 2 ms clock reports 68 strikes before summing the final 1.031 ms. The 200 ms clock reports 38 before summing 31.013 ms. Across the same 2.4–2.6 s window the largest corner impulse difference between clocks is below 1.30 × 10⁻¹² N·s.

A coarse and a fine integration can both reach an early event in their first substep. They then use the same physical interval and can agree despite substantial integration error. The solver now refines the interval up to the event itself. This also improves the existing single-strike path.

## Why the rocking ends

Let `M` be total mass, `I` roll inertia about the combined center of mass, `W` half-width and `H` upright center-of-mass height. Write `k = I/M + W² + H²`. Conservation of angular momentum about the arriving edge gives a speed ratio `ρ = 1 − 2W²/k`. For outgoing speed `v`, the next normal impulse is `MW(1 + ρ)v` and the remaining impact loss is `Mkv²/2`. The impulses form a geometric series. Summing alternating sides separately preserves the corner loads.

An excursion with speed fraction `s` gains height `y = kv²(1 − s²)/(2g)`. Its duration is the integral over `s` from zero to one of `2kv / (g √(W² − 2Hy − y²))`. The solver uses a convergent power series for the final small arcs. It checks friction, compression, shank clearance and the time remaining before completing the sequence. The omitted relative duration is bounded by 1.01 × 10⁻²⁰ before floating-point rounding. A test ends a step one nanosecond before the predicted limit and verifies that motion continues.

The independent calculation integrates the initial slide in three coordinates and uses numerical quadrature for each subsequent arc. It also compares the early returns with direct time integration. Across 25 runs, 11,620 steps, 1,196 explicit impacts and 22 settling events, the largest rest-time difference was below 3.49 × 10⁻¹² s. The inner model is an ideal rigid foot with no bounce. This comparison measures numerical agreement between solutions of that model.

![Energy and contact loads after the opposite push](settling-ankle-restart.jpg)

## Powered landing

![The two powered landing events on the fine and coarse clocks](settling-ankle-powered.jpg)

Both torque directions use 12 N·m for 30 ms, reverse with 5 N·m for 12 ms and then coast for 58 ms. The solver preserves both command boundaries. At 49.151 ms one edge lands with a 0.37685 N·s normal impulse. At 81.578 ms the flat return adds 2.07107 N·s. Both fall inside the single 58 ms coast interval. Checks compare the 2, 10 and 58 ms schedules against the 250 µs trajectory and its independent six-coordinate model.

## Scope

The original `step_moving_ankle_plane` API still rejects a second strike in one step. The opt-in sequence method handles up to 512 explicit strikes and refuses unresolved motion before publishing state or consuming a command. Interval times are relative to the start of the step. The examples convert them to simulation time. A right-boundary strike belongs to the ending step.

The analytical completion applies to centered, unpowered sticking side returns on a horizontal plane. Powered motion remains in the forward–vertical plane. Simultaneous pitch and roll, twisting friction and full lateral takeoff remain open. The example uses an isolated two-link system. Ordinary robot stepping and released binaries are unchanged.
