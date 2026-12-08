# Sliding with the ankle brake released

The lower leg leans **32.317°** and the foot turns **15.149°** in 200 ms. Both links started upright with the same diagonal velocity. The change comes from ground friction acting below the mass centers. There is no motor command. Moving the hinge to the lower leg's mass center removes that turning effect in the control run.

![Side and overhead views in gz-web-rs, with an independent calculation and a separate test at the support edge](free-ankle-slide.jpg)

## Run the comparison

Run these commands from the simulator checkout.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example free_ankle_slide > free.json
cargo test --locked --release -p gz-sim-cli --example free_ankle_slide
cargo test --locked --release -p gz-physics-rapier --lib
```

The [summary](free-ankle-slide.json) gives the peak errors over 8,291 steps, all eight edge times and the seven 2 ms runs. The full JSON includes each simulated and predicted state. The command fails if a comparison exceeds its tolerance.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082, then unpack the [four recordings](free-ankle-slide-replays.tar.gz) and start the replay server.

```sh
mkdir -p free-view
tar -xzf docs/measurements/local-manipulation/free-ankle-slide-replays.tar.gz -C free-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  free-view/lean/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F), click the scene and use the keys below. Restart the server with another folder in place of `lean` to switch recordings. White dots trace independent predictions. Yellow marks the pressure center. In the overhead views, green marks loaded corners and orange shows friction.

| Folder | View | What to watch |
|---|---|---|
| `lean` | 1 then F | A 6 kg lower leg pivots about a hinge 200 mm below its mass center. |
| `path` | 7 then F | The same 2 kg foot turns while four local friction directions change. |
| `control` | 1 then F | The pivot passes through the leg's mass center. Both links translate 241.14 mm in a straight line. |
| `edge` | 7 then F | A separate, slower slide on a grippier floor ends when one whole side unloads. |

## Where flat support ends

The main run starts at 1.2 m/s forward and 0.9 m/s sideways with friction coefficient 0.30. In 200 ms the corners slide an average of 176.283 mm weighted by their loads, dissipating 3.4874 J. Different points on a turning sole travel different distances.

The edge run starts at 0.7 and 0.3 m/s with friction coefficient 0.55. Two corners on the same side reach zero load at **43.093536 ms**. The remaining corners carry 30.666 and 40.392 N. A single unloaded corner still allows support on a triangle. In the rotated edge trial the friction coefficient is 0.48 and the boundary occurs at 61.930713 ms.

The opt-in Rust method `step_free_ankle_slide` advances only through the flat, sliding part of the requested interval. Check `reached_edge` and use `support.duration_s` for the actual elapsed time. In the 2 ms edge trial the final Bevy tick requests 44 ms. The sample's `time_ns` records that request and `time_s` records the physical time of the event. Playback ends at the event. A subsequent tipping solve would need to consume the remaining 0.906464 ms. This method requires an initially level foot, sliding at each corner, a transverse pitch hinge, vertical gravity and no bounce or drive. It rejects unsupported input before writing either link. The ordinary robot step is unchanged.

## How the motion was checked

Each corner has velocity **v** + **ω** × **r**. Its friction force opposes that velocity with magnitude μ times the corner's normal load. The solver balances force and torque on the two bodies, including the rotation of the hinge axis. It solves simultaneously for the leg's pitch acceleration, the foot's yaw acceleration and the loads needed to keep the sole flat. For a given pressure center it uses the nonnegative corner loads with the smallest sum of squares. When a corner unloads the solver recomputes the coupled forces with that load set to zero.

A fourth-order integrator compares full and half steps for both motion and impulses. It checks the total load on each side at intermediate times, refines near a possible interior minimum and bisects a bracketed loss of support. This numerical check was tested on the cases above. It does not guarantee that every possible brief excursion will be detected.

The independent reference uses Lagrange's equations for horizontal center-of-mass motion, pitch and yaw. It obtains the normal load and pressure from vertical momentum and angular momentum, and integrates in intervals of at most 20 µs. A separate closed-form check at upright launch uses the shank's transverse inertia and the initial friction force to predict pitch acceleration. The resulting pressure shift and friction moment predict yaw acceleration. With a centered hinge, distance after time t reduces to v₀t − μgt²/2 while the sole slides.

The example repeats seven configurations at 0.25, 0.5, 1 and 2 ms, including mirrored and reversed launches and a 0.43 rad rotation. Across those runs, position agreed within 1.05 × 10⁻¹³ m, orientation within 3.82 × 10⁻¹³ rad and event timing within 1.62 × 10⁻¹³ s. These are comparisons of two implementations of the same physical model. They do not measure error against a physical robot.
