# When a tilted robot foot lands on one corner

In the toe-first test the corner rebounds upward at **1.625 m/s** while the center of the foot is still falling at **1.595 m/s** immediately after impact. The floor pushes off-center, so the impulse turns the foot as well as slowing its fall. This experiment isolates that effect with a free rectangular body on a frictionless floor. It does not model the ankle yet.

![Gazebo comparison of the first corner strike and rebound, with the corner position error over 60 milliseconds](tilted-foot.jpg)

[Measurements and frames around impact](tilted-foot.json) · [Solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/tilted_foot/reference.rs)

## Watch the landing in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. From a source checkout, unpack the [four recordings](tilted-foot-replays.tar.gz) and start playback.

```sh
mkdir -p foot-view
tar -xzf docs/measurements/local-manipulation/tilted-foot-replays.tar.gz -C foot-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  foot-view/steep_rebound/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Use Shift+3 for the left camera and F to frame the scene. The yellow dot marks the striking corner. The white outline follows the independent calculation. Both runs publish at 2 ms intervals. The impact at 31 ms falls between the 30 and 32 ms frames. At 60 ms the event solver and reference both show a rotation of 78.479° since release. Ordinary stepping gives 77.055°.

Replace `steep_rebound` in the command with `toe`, `heel` or `spinning` for the other three recordings. These stop at 34 ms to isolate the first strike.

## Run the comparison

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example tilted_foot > tilted-foot.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example tilted_foot
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib box_plane
```

The 2 kg foot measures 240 × 120 × 60 mm. Its striking corner approaches the plane at 2.5 m/s. The nine cases on each grid cover toe, heel, initial spin, a rotated inertia tensor, a steep rebound, initial tangency, and impacts at 30 ms and one nanosecond either side. The example checks every public step. It supplies both solvers the same initial state without disclosing the expected impact time.

| Public step | Largest ordinary corner error | Largest event solver corner error |
|---:|---:|---:|
| 2 ms | 4.339 mm | 1.80 × 10⁻¹⁴ m |
| 1 ms | 2.125 mm | 7.39 × 10⁻¹⁴ m |
| 0.5 ms | 1.124 mm | 7.25 × 10⁻¹⁴ m |
| 0.25 ms | 0.592 mm | 7.08 × 10⁻¹⁴ m |

The error measures 3D separation of the same material corner at each sample. The ordinary solver reported the first impulse one step early in four trials, all with the strike one nanosecond after a boundary. The event solver passed all 36 cases. Its largest time error was below 2.31 × 10⁻¹⁵ s, largest normal impulse error below 1.01 × 10⁻¹³ N·s and largest spin error below 1.46 × 10⁻¹¹ rad/s. The ordinary solver reports an interval impulse only. These results check numerical agreement with an idealized collision, without establishing agreement with hardware.

## How a corner changes the impulse

Let **r** run from the center of mass to the striking corner in world coordinates, **n** point up, and **I** be the inertia tensor in world coordinates. For closing speed component u below zero and restitution coefficient e, the impulse and its angular effect follow from the contact velocity and the lever arm.

```text
u = n · (v + ω × r)
a = r × n
effective mass = 1 / (1/m + a · I⁻¹ a)
J = −(1 + e) u × effective mass
Δv = J n / m
Δω = I⁻¹ (J a)
```

The toe-first case has an effective mass of 0.439 kg and a normal impulse of 1.811 N·s. Using the full 2 kg mass would predict 8.25 N·s for the same restitution of 0.65. In the steep case the lever arm is shorter and the effective mass rises to 1.217 kg.

The solver conserves world angular momentum during free flight. It checks all eight corners and bounds how far each path can curve between samples. This catches a rotating corner that touches the plane even when both endpoints of the unconstrained flight are above it. The first closing crossing is refined with the current corner velocity and a bracketed fallback. The solver then applies the impulse and checks for another strike over the remaining time. The independent example starts at a prescribed contact pose, constructs its initial state by integrating backward, uses a full matrix inverse for the jump and advances the post-impact rotation with fourth-order Runge–Kutta. The [tests](../../../crates/gz-sim-cli/examples/tilted_foot/tests.rs) check this reference under refinement, plus Bevy pause, single stepping, reset and replay.

## Scope and failure behavior

`MultiFidelityBackend::step_box_plane` is opt-in. It requires one free centered cuboid and one fixed horizontal halfspace, zero combined friction, no joints or existing native contact history, and no imposed torque or damping. It accepts constant linear acceleration. The impact receipt gives the time relative to the public step, world point, effective mass, normal and angular impulses and signed corner speeds. A collision at the right endpoint belongs to that step. The example converts receipt times to absolute seconds in its output.

Edge or face contacts, a second strike in the same interval, unresolved rotation or contact timing, and sustained support return an error before a state change. The caller can retry with a smaller interval or use the ordinary solver. The search permits 512 subdivisions per flight and a maximum depth of 40. The angular integration compares successive grids through 4,096 subdivisions. The ordinary solver and robot defaults are unchanged.
