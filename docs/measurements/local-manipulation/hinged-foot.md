# How a fixed ankle changes the first landing

Keeping the ankle pinned more than doubled the ground impulse from **3.39 to 7.03 N·s** in this landing. Both feet came in with the same motion. The striking corner went from 2.5 m/s downward to 2.0 m/s upward in both cases. The pin constrains how the rest of the foot can move, so it takes a bigger impulse to reverse the corner's motion.

![Gz-web-rs shows the released ankle 60.61 mm from the pin and the hinged ankle still centered after 30 ms of rebound](hinged-foot.jpg)

[Measurements and sample frames](hinged-foot.json) · [Rust solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/hinge.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/hinged_foot/reference.rs)

## Watch both landings in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [recordings](hinged-foot-replays.tar.gz) from a source checkout.

```sh
mkdir -p ankle-view
tar -xzf docs/measurements/local-manipulation/hinged-foot-replays.tar.gz -C ankle-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  ankle-view/ankle/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Use Shift+3 for the left camera and F to frame the scene. The orange foot comes free at impact. The teal foot remains pinned. Rings mark the pivots, yellow dots track the striking corners and outlines show the impact pose. To watch the tilted axle, restart the server with `ankle-view/inclined/replay` and reconnect.

## Reproduce the comparison

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example hinged_foot > hinged-foot.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example hinged_foot
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib box_plane::hinge
```

The 2 kg foot measures 240 × 120 × 60 mm. Its local ankle point is (−105, 0, 18) mm relative to the center. In the horizontal axle recording the corner strikes at 30 ms with restitution 0.8. The two runs share the same approach. The free run starts at the incoming contact pose with the same linear and angular velocities and reports its impact at the start of its first advancing step.

| At contact | Released | Pinned |
|---|---:|---:|
| Effective mass at the corner | 0.7530 kg | 1.5628 kg |
| Ground impulse | 3.3883 N·s | 7.0324 N·s |
| Corner rebound speed | 2.0000 m/s | 2.0000 m/s |

The hinge speed changed from +17.162 to −13.729 rad/s. The pivot applied a linear impulse of (4.4684, 0, −2.2294) N·s and a pure angular impulse of (0.2631, 0, −0.0193) N·m·s in world coordinates. The angular impulse has zero component along the free hinge axis to rounding precision. These quantities exclude smooth loads such as gravity.

## Check against the equations of motion

For unit axle **a**, pivot-to-center vector **r**, world inertia **I** about the center, center force **F** and applied joint effort τ, the pivot inertia and equation of motion are

```text
Ip = a · I a + m |a × r|²
Ip θ″ = τ + a · (r × F)
```

For pivot-to-corner vector **p**, upward normal **n**, incoming normal speed vₙ and restitution e, the instantaneous jump is

```text
h = n · (a × p)
effective mass = Ip / h²
J = −(1 + e) vₙ Ip / h²
Δθ′ = J h / Ip
```

The solver tracks all eight corners during the swing, applies the jump at the first closing contact and integrates the remaining time. It recovers the pivot load from linear and angular momentum balance. The reference prescribes the impact pose and time, integrates backward and forward with fourth-order Runge–Kutta and obtains the impulse from the required change in angular speed. It separately predicts the released impulse using unconstrained inertia. The released trajectory in the replay comes from the [free box solver](tilted-foot.md).

The ordinary joint solver and the new step were each compared with that pinned reference for 60 ms. Eight cases ran at 2, 1, 0.5 and 0.25 ms steps. They cover horizontal, inclined and reversed axes, zero gravity, arrival 1 ns before or after a boundary, contact inside a step and contact at startup.

| Across 32 pinned runs | Ordinary step | New step |
|---|---:|---:|
| First impulse in the wrong interval | 7 | 0 |
| Largest corner position error | 90.734 mm | < 1.33 × 10⁻¹³ m |
| Largest pivot displacement | 34.23 µm | < 1.26 × 10⁻¹⁶ m |

The new step's largest ground impulse error was below 1.73 × 10⁻¹² N·s. Pivot impulse and couple errors stayed below 2.98 × 10⁻¹² N·s and 7.76 × 10⁻¹⁴ N·m·s. This measures numerical agreement for ideal rigid bodies. Real foot compliance and friction would change the landing.

## Scope

`MultiFidelityBackend::step_hinged_box_plane` is opt-in. It requires a centered box, one unbounded world revolute with compatible pose and velocity, a fixed horizontal plane and zero friction. It accepts gravity, a constant center force and held joint effort. It rejects motors, springs, stops, cached constraint impulses, ambiguous rotation, multiple simultaneous contacts and further strikes in the same interval before committing a step. A zero duration leaves commands pending. The returned time is relative to the step and the example reports absolute time. General robot stepping remains unchanged.
