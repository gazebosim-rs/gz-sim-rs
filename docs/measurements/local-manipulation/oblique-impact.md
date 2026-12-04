# How spin changes a landing

In the glancing bounce below, the ball approaches the floor at 2.5 m/s while moving sideways at 3.85 m/s. Under the chosen Coulomb impact law it should leave at 2.85 m/s horizontally. The ordinary solver gives 3.225 m/s. That small speed difference adds up to **11.18 cm of extra travel in 300 ms** at a 2 ms step. The opt-in event solver matches the predicted speed, spin and travel.

![Gazebo WebGPU replays of a sliding ball, a ball with backspin and a glancing bounce](oblique-impact.jpg)

[Measurements and selected frames](oblique-impact.json) · [Rust solver](../../../crates/gz-physics-rapier/src/plane_impact/friction.rs) · [Reference equations](../../../crates/gz-sim-cli/examples/oblique_impact/reference.rs)

## Watch in gz-web-rs

[Start the viewer](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. From a source checkout, unpack the [three recordings](oblique-impact-replays.tar.gz) and serve one at a time.

```sh
mkdir -p oblique-view
tar -xzf docs/measurements/local-manipulation/oblique-impact-replays.tar.gz -C oblique-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  oblique-view/slide/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Use Shift+3 for the left camera, then F to frame the scene. Change the directory in the command to try each recording. Each shows 151 measured samples at 2 ms intervals.

| Directory | What to look for |
|---|---|
| `slide/replay` | At 200 ms the ball rolls without slipping. Its center speed equals the speed of the rim relative to the center. |
| `spin/replay` | With 7 rad/s of initial backspin, the bottom still slips at 0.654 m/s at 200 ms. Rolling begins near 276 ms instead of 195 ms. |
| `bounce/replay` | The ball rebounds. At 300 ms the ordinary center has reached 0.968 m and the event solver and reference both reach 0.856 m. |

## Reproduce the measurements

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example oblique_impact > oblique.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example oblique_impact
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib plane_impact
```

The example compares 17 cases on each of four grids. It checks every public step, saving frames every 2 ms. The 2 kg sphere has radius 0.1 m and uniform solid inertia. Gravity is 9.81 m/s². The reference constructs an initial state from a chosen collision time and then evaluates motion directly from time since launch. Only the initial state and materials go to the solver.

Tests cover rebound, sticking on impact, backspin, overspin, diagonal travel, rolling on arrival, zero friction, vertical spin, changing spin axis and initial tangency. Additional trials shift impact or the end of sliding by one nanosecond either side of a step boundary. All 68 assigned the first impact and the first supported rolling sample to the expected intervals, including cases that never roll during the run.

| Step | Largest ordinary position error | Largest event solver position error |
|---:|---:|---:|
| 2 ms | 111.818 mm | 5.28 × 10⁻¹⁵ m |
| 1 ms | 111.989 mm | 5.11 × 10⁻¹⁵ m |
| 0.5 ms | 112.052 mm | 3.04 × 10⁻¹⁴ m |
| 0.25 ms | 112.087 mm | 3.10 × 10⁻¹⁴ m |

Across all steps the event solver stayed within 1.73 × 10⁻¹³ N·s of the predicted tangential impulse, 1.33 × 10⁻¹² rad/s of the predicted spin and 9.74 × 10⁻¹³ J of the independent energy balance. The largest orientation disagreement was below 1.58 × 10⁻¹² rad. These figures measure agreement with a specific idealized contact law. They do not establish accuracy against a physical ball or a jointed robot.

## Which friction law is being tested?

The [normal solution](plane-impact.md) supplies the impact time and vertical impulse. For a centered isotropic sphere the tangential slip is the horizontal part of `u = v + ω × r`, where `r` points from the center to the contact. The event solver applies friction opposite slip. For normal impulse `Jn`, the friction impulse magnitude is

```text
min(μ Jn, |u| / (1/m + R²/I))
```

The second term is the impulse that brings the contact point to rest. The solver uses the body's actual inertia. For the reference sphere, `I = 2 m R² / 5`, so the stopping impulse is `2 m |u| / 7`. Friction changes both linear and angular momentum. During steady sliding, friction acts until slip reaches zero. The solver integrates the time spent sliding and the remaining rolling motion separately. In the absence of a drive, no friction is needed to maintain rolling. Spin about the contact normal is unchanged.

For the glancing case restitution is 0.6 and friction is 0.25. The normal impulse is 8 N·s. The event solver uses this full impulse for the friction limit, giving 2 N·s. The ordinary solver gives 1.25 N·s, measured from horizontal momentum change. This agrees with applying friction to the initial 5 N·s compression impulse. The vendored [ordinary constraint solver](../../../third_party/rapier3d-f64-0.36.1/src/dynamics/solver/contact_constraint/contact_with_coulomb_friction.rs) applies a separate normal restitution pass. Shortening the step alone does not reconcile those two impact models.

The independent energy check accounts for normal restitution loss and friction work. For fixed-axis spin the rotation increment has a closed form. When the axis changes during sliding, the solver composes rotations with a fourth-order Magnus approximation and checks convergence by doubling subdivisions. The reference integrates the quaternion differential equation separately with fourth-order Runge–Kutta.

## Scope

Call `MultiFidelityBackend::step_sphere_plane` in the Bevy physics phase. Its receipt includes `tangential_impulse_ns`, the world-frame impulse on the ball, and the existing normal impulse and first impact time. The public normal reaction remains purely normal. The ordinary solver and robot defaults are unchanged.

The method handles a single centered dynamic sphere and fixed horizontal plane, without joints or pre-existing native manifolds. Spin and frictional sliding require isotropic inertia. It rejects external torque, damping and lateral acceleration under friction. The model has no rolling resistance or torsional friction. If the step requires more than 4,096 distinct impact iterations while slipping or the changing-axis rotation fails to converge within 4,096 subdivisions, the step fails before changing the world. A shorter step can resolve those limits.
