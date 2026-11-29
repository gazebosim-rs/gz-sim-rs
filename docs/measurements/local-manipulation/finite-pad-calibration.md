# Finite gripper pad calibration

Two compliant jaws holding a 200 g sphere began slipping at **944 ms** on the RTX 5090 and in an independent CPU calculation using the same pad material. The rigid-jaw GPU run first slipped at **962 ms**. At a nominal 1.9 N per jaw, the 4,000 N/m pads let the payload fall while the rigid jaws held it. [Measurements](finite-pad-calibration.json)

[![The sphere dropping between the jaws in gz-web-rs at 1.080 seconds](finite-pad-calibration.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11601%2F)

## Run and view

From the repository root, use a fresh output directory. The first command runs the complete twelve-fixture course. The second holds a fixed 3.3 N nominal preload for the spring calibration. Its recorded equilibrium force is 2.588235 N at each jaw. Each run writes the world, every millisecond of observations, a summary and playable GPU and Rapier recordings.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features --features gpu-batch \
  -p gz-sim-cli --example gripper_slip_course -- 'NVIDIA GeForce RTX 5090' \
  target/finite-pad --pad-stiffness 4000 --pad-damping 10
RUSTC_WRAPPER= cargo run --release --locked --no-default-features --features gpu-batch \
  -p gz-sim-cli --example gripper_slip_course -- 'NVIDIA GeForce RTX 5090' \
  target/static-pad --case static-3.3 --pad-stiffness 4000 --pad-damping 10
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli \
  --bin gz-sim-rs -- --server --replay --web-viewer 11601 target/finite-pad/release/replay
```

With gz-web-rs running on port 8082, open the recording and press Play. The downloadable archive includes the GPU and Rapier recordings of four trials, all nine bench results and summaries of the stiffness and damping sweeps. [Watch the release](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11601%2F) · [Download the measured runs](finite-pad-calibration.tar.xz)

## Phases 51–62

| Phase | Delivered or tested | Result |
|---:|---|---|
| 51 | Opt a sphere gripper into a physical pad material | The SDF GPU plugin accepts the pair `pad_stiffness_n_m` and `pad_damping_ns_m`. Each jaw uses the specified stiffness and damping. Existing rigid and centered worlds retain their original settings. |
| 52 | Solve compression and friction together | The native substep enforces unilateral spring and damper forces through both jaws, a rigid table and the travel limits. Coulomb friction uses the solved pad normal reaction. Compressed pads retain their indentation, and an opening gap releases the load. |
| 53 | Build an independent CPU reference | A direct f64 integration uses the symmetry of these fixtures, computes closest points on the pads, evaluates normal forces explicitly, and solves symmetric friction and floor support. Its default time step is 15.625 µs versus 250 µs on the GPU. A separate full 3D Rapier world runs beside both. |
| 54 | Isolate static indentation on hardware | Nine fixtures crossed 1,000, 4,000 and 16,000 N/m pads with 1.1, 3.3 and 6.6 N nominal actuator preloads. With no lateral table friction, each jaw's settled normal force matched the series-spring solution within 1.4e−13 N. Depth ranged from 0.0643 to 3.143 mm. |
| 55 | Check unequal loads on the resting sphere | Restoring table friction of 0.3 let the table support a lateral reaction. Individual loads differed by up to 4.54% from the equal-jaw prediction. This control exposed why the isolated bench needs a frictionless table. |
| 56 | Measure the initial squeeze | At 4,000 N/m and 10 N s/m, peak millisecond-average normal force per pad was 11.710 N on the GPU and 11.916 N in the direct CPU solve. The same experiment at 30 N s/m produced a 9.17% peak error. Highly damped onset needs finer time resolution for peak-force work. |
| 57 | Vary material, mass and friction | Four material settings and twelve trials gave 48 independent comparisons. The GPU and direct CPU agreed on every initial lift, final hold/drop and all 23 slip onset times. Across all 48 trajectories the greatest sphere position difference was 0.313 mm. |
| 58 | Check slip, reacquisition and ground impact | All 20 qualifying returns landed within one public millisecond of the direct CPU run. With 4,000 N/m pads the shrinking clamp slipped at 944 ms and landed at 1,128 ms. Reclosing at 963 ms caught the sphere. |
| 59 | Compare the independent 30 Hz Rapier run | A 2,000 N/m, 10 N s/m material fitted to the 200 g release produced 923 ms onset versus Rapier's 925 ms. With 80 g, onset differed by 37 ms. With 350 g, Rapier established an initial lift that this material missed. The fitted setting does not transfer reliably between loads. |
| 60 | Refine and repeat the calculation | Doubling the direct CPU subdivisions from 64 to 128 preserved 944 ms onset and 1,128 ms landing. A repeat hardware launch reproduced the 1,400-step trace and both archives byte for byte. |
| 61 | Time the released entry points and exercise regressions | In four alternating, CPU-pinned pairs, the median public-step p95 was 0.512 ms with finite pads and 0.706 ms with rigid jaws. Individual finite-pad p95s ranged from 0.324 to 2.117 ms on the shared host. All five gripper tests passed in debug and release, including nine analytic loads and a nonadhesion check. |
| 62 | Verify the visible result and coverage | Chromium played and rewound the actual archived GPU run, checking 1,128 poses and shapes across 141 frames. Instrumentation covered over 95% of changed executable lines and regions in the production paths and runnable example. [Coverage counters and browser receipt](finite-pad-calibration.json) |

## Model and interpretation

Each pad follows a unilateral Kelvin–Voigt normal law. For compression `d` in metres and its rate in metres per second, the normal force is `max(0, k*d + c*d_dot)` while the surfaces touch. The GPU evaluates the force at the corrected substep endpoint, using a predicted contact normal and trapezoidal position update. The public impulse is the sum of the four native substeps. Both jaws use the same material. Angular response, the table, Coulomb friction and the joint drives continue to take part in the solve. The shape represents a compliant contact surface on fixed pad geometry. Large through-thickness deformations and three-dimensional elastomer strain are outside this comparison.

At static balance, the 1,100 N/m actuator and the pad carry equal force. A nominal jaw preload `F0` gives actual force `F0*k/(1100+k)` and compression `F0/(1100+k)`. On the ordinary frictional table, small squeeze transients can leave an offset that static friction sustains. Removing table traction in the calibration fixtures makes the independent equal-force prediction applicable to each jaw.

The trace labels `gpu`, `direct_pad_cpu` and `cpu` refer to the GPU, the explicit matched-material reference, and Rapier respectively. Rapier uses its existing native moving-contact softness, specified in hertz. Its archived frame sequence is `cpu-replay`. The direct reference is available at every tick in `trace.jsonl`; it assumes the mirror-symmetric grippers, geometry, initial state and commands constructed by this example. The measured fits are simulation comparisons. Measurements from a physical pad would be needed to calibrate a particular robot.
