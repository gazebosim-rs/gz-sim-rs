# How a landing travels through a moving ankle

A 2 kg foot lands on one corner. Attaching a moving lower leg raises the ground impulse from **2.24 to 3.73 N·s**. Tripling the lower leg's mass raises it again to **4.41 N·s**. The heavier leg receives a larger upward impulse through the ankle, yet its downward speed changes less.

![The released ankle opens a gap while the 3 kg and 9 kg lower legs stay connected in gz-web-rs](moving-ankle.jpg)

[Measured results](moving-ankle.json) · [Rust solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/moving_ankle/reference.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. From the simulator checkout, unpack the [two recordings](moving-ankle-replays.tar.gz) and start playback.

```sh
mkdir -p ankle-view
tar -xzf docs/measurements/local-manipulation/moving-ankle-replays.tar.gz -C ankle-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  ankle-view/comparison/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Use Shift+3 and F to frame the scene, then zoom out one tick. Orange releases the joint at impact. Teal keeps a 3 kg lower leg attached and blue carries 9 kg. The gauges track ground impulse, ankle impulse magnitude and the distance between the two ankle points. At 44 ms the orange points are 41.06 mm apart. To see just the released and 3 kg cases, restart with `ankle-view/pair/replay` and reconnect.

## Reproduce the experiment

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example moving_ankle > moving-ankle.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example moving_ankle
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib box_plane::moving
```

The command writes the full frame history. The checked-in measurements summarize it. In the replay trials the toe strikes at 20 ms with a downward speed of 1.8 m/s. Restitution of 0.65 gives an upward rebound of 1.17 m/s in every lane. All three start from the same incoming motion.

| At impact | Released | 3 kg leg | 9 kg leg |
|---|---:|---:|---:|
| Ground impulse (N·s) | 2.2363 | 3.7284 | 4.4096 |
| Ankle impulse magnitude (N·s) | 0 | 1.2641 | 2.4226 |
| Mean ankle force magnitude over 2 ms (N) | 0 | 632.06 | 1,211.30 |
| Upward component on leg over 2 ms (N) | 0 | 486.64 | 889.69 |
| Instantaneous reduction in leg fall speed (m/s) | 0 | 0.32443 | 0.19771 |

The ankle also transfers horizontal momentum, so the total force exceeds its upward component. These forces are interval averages. Shortening the interval around an ideal instantaneous impact increases its average force. A physical peak force would require a compliance model.

## Independent checks

The solver follows the ballistic center of mass, integrating the lower leg's orientation and the ankle's relative motion between strikes. At contact it solves for three changes in leg angular velocity and one change in joint speed. For the rotational mass matrix A, the corner's normal velocity Jacobian g in those four coordinates and total mass M, the inverse contact mass is 1/M + gᵀA⁻¹g. Multiplying the contact mass by the required change in corner speed gives the ground impulse J.

The reference starts from prescribed incoming states. It solves six simultaneous equations using the two bodies' separate masses and world inertia tensors. Three rows keep the ankle points moving together, two enforce equal angular velocity perpendicular to the hinge and one imposes restitution at the corner. This independently gives the ground impulse, ankle impulse and bearing couple. The couple transmits no torque around the free axis.

For leg and foot masses s and f, the mean force on the foot over time h is

```text
F = [s f Δ(v_foot − v_leg) − s J n] / [(s + f) h]
```

Here n points up. Uniform gravity cancels in the relative velocity. Every interval also checks F against the leg's separate momentum balance, s (gravity − Δv_leg / h). In 16 trials with no initial rotation and a strike exactly at the end of a step, the analytical ankle impulse divided by h independently predicts the full average. A separate test checks the continuous centripetal force of a straight, freely rotating pair over 100 steps without impact.

Eight cases ran at 2, 1, 0.5 and 0.25 ms. They include reversed and inclined axes, swinging entry and arrival 1 ns either side of a step boundary. All 32 passed.

| Quantity | Largest absolute error |
|---|---:|
| Ground impulse | < 1.20 × 10⁻¹⁴ N·s |
| Ankle impulse | < 7.50 × 10⁻¹⁵ N·s |
| Ankle couple impulse | < 3.02 × 10⁻¹⁶ N·m·s |
| Average force against analytical impact, 16 aligned runs | < 3.13 × 10⁻¹¹ N |
| Average force against leg momentum balance, all intervals | < 7.61 × 10⁻¹² N |
| Total linear momentum including gravity and ground impulse | < 5.36 × 10⁻¹⁴ N·s |
| Angular momentum about the moving center of mass | < 6.68 × 10⁻¹⁵ N·m·s |
| Energy including the loss at impact | < 1.20 × 10⁻¹² J |
| Distance between connected ankle points | < 1.46 × 10⁻¹⁶ m |

The analytical comparison covers the impact. During rebound the example checks conservation and joint continuity. It has no closed-form reference for the full rotating trajectory.

## Scope

`MultiFidelityBackend::step_moving_ankle_plane` is opt-in. It advances two centered boxes in uniform gravity with one free revolute ankle and a fixed horizontal plane. This comparison uses zero friction. The [frictional ankle comparison](frictional-ankle.md) adds sliding and sticking at the strike. The lower leg must clear the floor. Motors, limits, springs, applied loads, cached constraint impulses and ambiguous or multiple strikes require another solver. Unsupported steps leave both links unchanged. Ordinary robot stepping remains unchanged.
