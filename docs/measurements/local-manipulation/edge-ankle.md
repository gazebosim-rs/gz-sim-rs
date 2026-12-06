# How a moving foot lands on an edge

Both ends of the 120 mm toe edge touch the ground together. The ankle axis determines how much of the landing impulse each end carries. Turning the axis by 2.9° moves the combined upward push 34 mm from the middle. At 16.7° one end carries the entire impulse and lifts the other end clear.

![Three gz-web-rs landings show the impulse moving from the middle to the right end of the toe edge](edge-ankle.jpg)

[Measurements](edge-ankle.json) · [Rust solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/edge.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/edge_ankle/constraints.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [front and oblique recordings](edge-ankle-replays.tar.gz) in the simulator checkout.

```sh
mkdir -p edge-view
tar -xzf docs/measurements/local-manipulation/edge-ankle-replays.tar.gz -C edge-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  edge-view/front/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Use Shift+3 and F, then zoom out one tick. Pause at 20 ms. The first two gauges measure the left and right impulses. The yellow dot marks where the combined normal impulse acts. These readings stay visible as the foot rebounds. Restart with `edge-view/oblique/replay` to see the foot's pitch and lift.

## What changed

Each lane uses the same 2 kg box foot and moving 3 kg lower leg. Both corners approach at 1.8 m/s on a frictionless horizontal floor. The ankle connects the same two points in every lane. Only the hinge axis changes.

| Hinge rotation from the toe edge | Left impulse (N·s) | Right impulse (N·s) | Load split | Position from middle |
|---|---:|---:|---:|---:|
| 0° | 1.5435 | 1.5435 | 50 / 50 | 0 mm |
| 2.9° | 0.6776 | 2.4504 | 22 / 78 | 34.0 mm right |
| 16.7° | 0 | 3.9440 | 0 / 100 | 60.0 mm right |

With restitution 0.65, the target rebound speed is 1.17 m/s. In the third lane the push from the right end already sends the left end upward at 1.66 m/s. Forcing the left end down to 1.17 m/s would require the ground to pull on the foot. The solver sets its impulse to zero.

## Reproduce the checks

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli --example edge_ankle > edge-ankle.json
RUSTC_WRAPPER= cargo test --release --locked -p gz-sim-cli --example edge_ankle
RUSTC_WRAPPER= cargo test --release --locked -p gz-physics-rapier --lib box_plane::moving::tests::edge_tests
```

The example writes every frame. The checked-in measurements summarize nine cases at 2, 1, 0.5 and 0.25 ms. They include a mirrored hinge, a half turn in world coordinates, an oblique axis, initial spin and contact one nanosecond before and after a step boundary. All 36 frictionless comparisons passed.

| Quantity | Largest absolute error |
|---|---:|
| Impulse at either end | < 2.36 × 10⁻¹⁴ N·s |
| Rebound velocity at either end | < 7.55 × 10⁻¹⁵ m/s |
| Position of combined normal impulse | < 7.14 × 10⁻¹⁶ m |
| Ankle impulse | < 7.54 × 10⁻¹⁵ N·s |
| Mean ankle force, 20 steps ending at impact | < 1.93 × 10⁻¹¹ N |
| Energy balance through rebound | < 1.59 × 10⁻¹² J |

## How the two ends interact

The solver builds the velocity change at each endpoint caused by an impulse at either endpoint. For frictionless contact, W is the resulting two-by-two matrix of normal responses. Let b be the required change in normal speed, −(1 + e) v⁻. The impulses j satisfy

```text
j ≥ 0        W j − b ≥ 0        jᵢ (W j − b)ᵢ = 0
```

The calculation solves both rows together, then drops a row if it would need tension. The independent reference instead keeps both rigid bodies' separate mass and inertia tensors. It solves five hinge constraints and two endpoint constraints, explicitly trying the possible sets of loaded endpoints. It checks momentum, energy, joint continuity, step timing, and the point where the combined normal impulse acts.

[The friction calculation](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/grip.rs) also allows both endpoints to grip, one to slide, or both to slide. Each loaded end has its own Coulomb limit. The two ends share one velocity along the edge. When both grip, equal and opposite impulses along the edge leave the motion unchanged. The solver chooses the feasible split with the smallest sum of squared impulses. It tries two loaded ends first, starting with grip, then checks whether a single end can clear the opposite endpoint. The two sliding directions are solved together using Newton iterations. The total angular impulse includes the twisting effect of both tangential reactions.

Separate Rust tests compare symmetric frictional landings with an analytical two-angle model, check the grip threshold and mixed sliding, and reverse the box's local vertex order while preserving the physical assembly. They also check the friction couple on a spinning foot, reject energy gain and confirm a failed second impact leaves both bodies unchanged. Bevy tests cover pause and reset.

## Scope

`MultiFidelityBackend::step_moving_ankle_plane` remains opt-in. Its `edge` report contains two entries in increasing local coordinate order, even when one carries zero load. The aggregate report uses the normal impulse center and retains the complete ground moment. Both ends must be closing on the same horizontal plane. The step rejects unsupported contacts or unresolved impulses before updating either body. The [flat sole example](sole-ankle.md) extends the calculation to four corners. Repeated strikes within one step and sustained support remain outside this solver. Ordinary robot stepping is unchanged.
