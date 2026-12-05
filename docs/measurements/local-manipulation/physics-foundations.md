# Checking the equations behind the robot

The local multi-fidelity backend advances rigid bodies and reduced-coordinate joints with Rapier in double precision. The Rust example below computes separate reference solutions from the authored masses, geometry, forces and time. It checks the simulated state against them and exits unsuccessfully if a check fails. No controller or gait is needed for these checks.

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example physics_foundations > physics.json
```

[Measured results in SI units](physics-foundations.json) · [Reference equations and acceptance tests](../../../crates/gz-sim-cli/examples/physics_foundations)

![Position, rebound, conservation and moving-arm measurements](foundations-equations.jpg)

## What the tests establish

* **Rigid motion.** With uniform acceleration, the expected position is `x₀ + v₀t + at²/2`. The torque acts along a rotated principal axis so the corresponding angular acceleration is `τ/I`. Over 400 ms, reducing the step from 4 to 0.5 ms reduced position error from 1.759 to 0.220 mm. Orientation error fell from 0.480 to 0.060 mrad.
* **Joint coupling.** Two rectangular links have analytically computed moments of inertia. The example solves the two-by-two system `M(q) q̈ = τ − C(q,q̇) q̇ − ∇V(q)` independently. It checks both relative joint rates and absolute link rates from rest. The moving test repeats a 180 ms warm-up before each measurement and checks the incoming angles and velocities. Omitting velocity terms reverses the predicted direction of elbow acceleration. The largest acceleration error fell from 0.0453 to 0.00566 rad/s² as the measurement interval shrank from 1 ms to 125 µs.
* **Contact.** For a sphere hitting a plane the normal impulse is `m(1+e)|vₙ|`. Both 5 and 8 N·s matched. The rebound height still lagged by 0.481 mm at 20 ms with the shortest step tested. Under gravity, a stationary sphere received 20 N of support and drifted by at most 0.071 mm. With Coulomb friction a sliding solid sphere reached rolling at `2v₀/(7μg) = 150 ms`. Translation and spin independently check the tangential impulse.
* **Conservation.** For a free asymmetric body the test recomputes linear momentum, world angular momentum and kinetic energy from the measured pose and velocities. Over one second at a 1 ms step the largest relative changes were 0%, 0.01372% and 0.00103% respectively, rounded up. These are finite-duration measurements.

## Choosing a step from measured disagreement

`MultiFidelityBackend::estimate_contact_grid` compares two integrations of one public interval. Each starts from the same body and joint states, contact caches and pending inputs. It compares 1 versus 2 substeps, then 2 versus 4 and so on. It uses the maximum over every link of the position, shortest rotation angle, linear velocity and angular velocity differences. For each pair it also compares the accumulated normal impulse vector and scalar magnitude. A missing pair contributes zero. The estimator does not measure a separate tangential impulse error.

The Bevy example runs the probes **after** actuator commands arrive. It advances the live world once on the selected grid, holding forces and torques constant across its substeps. One-time impulses are already in the starting state. Only the live solve updates sensors and playback. The controller still updates once per millisecond. The estimator supports local coupled rigid worlds and rejects independently clocked or parked assemblies.

`--error-control 1` requests local differences no larger than 1 µm, 10 µrad, 1 mm/s, 0.01 rad/s and 0.001 N·s, respectively. The multiplier scales all five limits. These are example accuracy requests. No robot geometry or gait threshold enters the selection. The first finer grid meeting all limits wins. At the cap the example uses the finest available grid and explicitly records any miss. The default cap is 16. The API permits powers of two from 2 through 64. The extra probes cost `2N − 1` solves for a selected grid of `N`, plus `N` live solves.

The constant-acceleration example checks the estimate against an exact solution. On a uniform grid with first-order error proportional to step length, the difference between adjacent grids equals the finer grid's error. For requested position limits of 50, 10, 2 and 0.1 µm the solver selected 2, 8, 32 and 64 steps. The observed errors were 25, 6.25, 1.5625 and 0.78125 µm. The last trial reported a miss. Impact and changing contact sets can break that error scaling.

## Reproduce the 8 mm landing

These six trials share an 8-step history through 3.600 s. The only change is how contact is integrated for the following 200 ms. The robot receives the same 60 N sideways push and its first platform load occurs at 3.613 s in every trial. The world, trajectory and pressure journal match byte for byte through the common starting point. The trials end at 3.810 s, ten controller ticks after the finer interval.

```bash
set -e
RUSTC_WRAPPER= cargo build --locked --release -p gz-sim-cli --example humanoid_terrain
walk=(target/release/examples/humanoid_terrain --height-mm 8 --continuous --push-n=-60 --foot-pressure --timings)
mkdir landing
prefix=(--reference-substeps 8 --ticks 3810)
"${walk[@]}" "${prefix[@]}" landing/fixed-8
for n in 16 32 64; do
  "${walk[@]}" "${prefix[@]}" --landing-window 3600..3800 --window-substeps "$n" "landing/fixed-$n"
done
for scale in 1 10; do
  "${walk[@]}" "${prefix[@]}" --error-window 3600..3800 --error-limit 64 --error-control "$scale" "landing/adaptive-$scale"
done
```

![Impulse and center of mass changes across six matched landings](foundations-landing.jpg)

The 64-step run is a numerical comparison. **The landing has not converged.** Moving from 16 to 32 steps increased the final center-of-mass difference from 0.399 to 2.141 mm. Tight adaptive stepping reduced the largest separation to 0.849 mm but missed its local tolerances in 184 of 200 ticks. It took 37,336 solves including probes, compared with 3,200 at fixed 16. Fixed 16 also gave a smaller final separation and a smaller cumulative impulse difference. Error control remains opt-in.

Every controlled tick produces one row in `step-errors.jsonl`, indexed by its starting tick. The corresponding observation and pressure appear at the next tick. The summary in `result.json` counts committed solves over the entire trial, including the fixed prefix and suffix. The figure counts work only within the 200 ms comparison window. For a continuous 30-second test, omit the window and prefix.

```bash
"${walk[@]}" --error-control 1 landing/full
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- landing/full/replay --server --replay --web-viewer 9002
```

[Start gz-web-rs](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) · [Connect to local playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
