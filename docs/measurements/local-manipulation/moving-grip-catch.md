# Catching a falling parcel during carriage travel

The moving gripper caught and placed its parcel in five trials. During the sixth, the parcel passed below both fingers before the delayed command could act. Both the adaptive and continuously fine simulations recognized the miss. [Measurements](moving-grip-catch.json) · [Recordings and per-tick forces](moving-grip-catch.tar.xz)

[![The red parcel falling between the moving orange and green jaws above the blue receiver](moving-grip-catch.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11602%2F)

| Phase | Implemented and checked |
|---:|---|
| 63 | Command the three prismatic joints of the local Bevy gripper to rise, reverse and lower an offset-inertia parcel over a narrow stand and a broad catch tray. External effort drives each joint. The parcel remains a free rigid body. |
| 64 | Force both fingers outward during travel. Record force on each finger and the receiver every 200 µs. All five catches include at least 27 ms without measurable pad or receiver contact. |
| 65 | Detect downward motion using the parcel position and velocity relative to the moving pads, after observing bilateral pressure. The guard receives neither the fault time nor the expected case outcome. |
| 66 | Apply reclosure after a measured delay. At 6 ms the ordinary rising case dropped 3.97 mm relative to the pads. At 22 ms it dropped 8.54 mm. |
| 67 | Change the release point from 360 to 250 ms during ascent. The carriage was rising at 0.314 m/s at the early release. |
| 68 | Release again on descent. The carriage was descending at 0.257 m/s and both runs recovered the grasp at 568.4 ms. |
| 69 | Increase the payload from 200 to 270 g at unchanged jaw effort. The heavier object required 0.0887 N·s of upward catch impulse in the adaptive run and 0.0900 N·s in the fine run. |
| 70 | Check unsupported flight against gravity before closing. Both grids integrated vertical velocity to within 4 × 10⁻¹² m/s of the ballistic prediction in all six cases. |
| 71 | Reject a 150 ms response once the parcel has fallen beyond the pads' 74 mm reach bound. Both runs left the jaws open and registered zero catch impulse. |
| 72 | Require 10 ms of bilateral pressure and relative speed below 0.012 m/s to confirm a catch. Weakening the grip on first receiver load lets the stand take the weight. Opening requires 20 ms of receiver load above 80% of the parcel weight. |
| 73 | Compare matched public ticks against a separately initialized CPU run using 200 native 1 µs steps per public tick. The worst successful-catch trajectory difference was 0.165 mm. The two solutions agreed on catch timing within 0.6 ms. |
| 74 | Export both grids for each case and verify playback in gz-web-rs. The 22 ms delayed replay displays all 145 frames, 870 visual poses and shapes, and rewinds to time zero. |

## Numerical qualification

Both runs load the same SDF into separate local multifidelity worlds and run their own feedback controllers. The adaptive run uses the authored contact-refinement policy. The continuously fine CPU run uses the same underlying rigid-body solver and forces 200 native intervals with four solver iterations each. Gravity also supplies a separate analytic check during free flight. The box-shaped parcel uses the authored 30 kN/m CPU pad contact material. The spherical GPU calibration has its own measured force curve. [Finite pad calibration](finite-pad-calibration.md) Sensors, feedback and actuator commands use the same 200 µs public clock. Each 1.44 s run records 7,200 observations.

| Case | Travel speed at loss (m/s) | Catch time after fault (ms) | Catch impulse, adaptive / fine (N·s) | Peak COM path difference (mm) | p95 step, adaptive / fine (µs) |
|---|---:|---:|---:|---:|---:|
| Rising | +0.300 | 37.4 | 0.06726 / 0.06782 | 0.161 | 26.28 / 5,697 |
| Early rising | +0.314 | 37.8 | 0.06615 / 0.06608 | 0.078 | 25.53 / 6,663 |
| Falling | −0.257 | 38.4 | 0.07034 / 0.07034 | 0.083 | 25.27 / 6,028 |
| Delayed | +0.300 | 51.2 | 0.08964 / 0.08993 | 0.088 | 25.54 / 6,019 |
| Heavy | +0.300 | 37.4 | 0.08868 / 0.08998 | 0.165 | 26.56 / 5,801 |
| Miss | +0.300 | Missed | 0 / 0 | 0.069 before impact, 53.350 over the full run | 25.30 / 5,270 |

The gate requires carriage speed above 0.12 m/s in the requested direction, at least 5 ms of unloaded flight, ballistic velocity error below 10⁻⁶ m/s, pre-impact path error below 1 mm, receiver arrival within 7 ms and final support within 1% of the weight. Successful catches additionally require catch timing within 5 ms, release within 10 ms, impulse agreement within 0.005 N·s and full trajectory agreement within 2 mm. The last 40 ms must have under 0.02 N pressure at each finger. Timings measure the Bevy step alone in one release run per case pinned to a logical CPU, while the host was also running other work. They describe this machine and run.

The long-delay parcel struck the narrow stand in both runs, tipped off and came to rest on the lower tray. First impact differed by 0.2 ms. Its final COM positions differed by **50.24 mm**. The miss gate covers free flight, rejection and final supported weight. Post-impact tumble and landing position remain unresolved.

## Run and replay

Use a fresh output directory. The example accepts `rising`, `early`, `falling`, `delayed`, `heavy` or `miss`. It writes the SDF, an acceptance report, two CSV traces and two native recordings, and returns a failing status when a numerical gate fails.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example moving_grip_catch -- delayed target/moving-catch
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- --server --replay --web-viewer 11602 target/moving-catch/adaptive/replay
```

With gz-web-rs running on port 8082, open the linked image above. The delivered archive contains the same recordings under `moving-grip-catch/<case>/replay` and `moving-grip-catch/<case>/fine/replay`. Compare the replay manifests, frames and traces byte for byte. Exclude the two machine-dependent p95 values when comparing summaries.

```sh
RUSTC_WRAPPER= cargo test --release --locked --no-default-features -p gz-sim-scene --lib grasp_guard::airborne_catch
RUSTC_WRAPPER= cargo test --release --locked --no-default-features -p gz-sim-cli --example moving_grip_catch
```

Three guard regressions, the trajectory-gate regression and strict release Clippy passed. The shared gripper fixture also ran its original nominal, mirrored and wrong-receiver trials. Changed executable code reached **344/352 lines (97.73%)** and **631/656 regions (96.19%)** under LLVM instrumentation. Both affected crates independently exceeded 95% on each measure.
