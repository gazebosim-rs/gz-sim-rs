<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# First stand impact after a missed catch

The missed parcel reached the stand with the same spin, pose and velocity in all four trials. The 200 µs solver let it balance on the stand. The other three let it tip onto the tray. At first loading the coarse solver spread the weight across four points on opposite edges. The finer solvers found two loaded points at the same edge. The 1 µs and 0.5 µs runs landed on the same side, with resting positions **5.05 mm apart**. [Watch the coarse parcel stay on the stand](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11613%2F) · [Watch the 0.5 µs run in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11607%2F) · [First-contact witnesses, momentum and trajectories](missed-impact.json)

## Eight checkpoints

| Phase | Physical question and test | Result |
|---|---|---|
| 101 | Identify the last unloaded state suitable for branching before the missed parcel first meets the finite stand. | At 525.0 ms the 200 g parcel COM was 300.069 mm high and descending at 1.31827 m/s. Neither jaw nor support carried load. The parcel had a small positive pitch and spin. |
| 102 | Run the complete articulated world and identical 1 µs approach four times. | The parcel pose and twist matched exactly at the cut, as did the digest of the 2,625 preceding public observations and held inputs through the cut. The independent branch runs preserve the same bodies, warm state, gravity and 200 µs controller clock. |
| 103 | Change only the native step after the cut, keeping four solver iterations per native interval. | One 200 µs solve, ten 20 µs solves, 200 one-microsecond solves and 400 half-microsecond solves per public interval completed the entire 1.44 s run. The one-microsecond branch reproduced the original continuously fine parcel endpoint exactly. |
| 104 | Inspect the signed normals, frozen levers, solver anchors and impulses in the first loaded native solve. | At 525.400 ms the 200 µs solver applied load near both X = −7 mm and X = +13 mm. The 20, 1 and 0.5 µs solvers loaded only the +13 mm edge. The two points there lay near Y = ±10 mm. |
| 105 | Measure linear impulse and angular impulse through 10 ms of contact. | Relative to the 0.5 µs trajectory at the same public boundary, the 200 µs solve differed by 0.05196 N·s and 0.000285 N·m·s. At 1 µs the differences were 0.00282 N·s and 0.0000140 N·m·s. |
| 106 | Identify the first public tick at which the trajectory difference exceeds each distance threshold. | Against 0.5 µs, the 200 µs branch exceeded 0.1 mm at 525.8 ms and 1 mm at 529.2 ms. The 20 µs branch exceeded 1 mm at 591.0 ms and the 1 µs branch at 616.6 ms. |
| 107 | Follow the independent branches to final support. | The coarse parcel remained on the stand. The 20 µs parcel tumbled toward negative Y. The 1 and 0.5 µs parcels hit the tray at 679.2 and 679.6 ms, respectively, and settled toward positive Y. |
| 108 | Repeat the full experiment and check portability and endpoint sensitivity. | All four replay directories, 7,200-row controller traces and cut states reproduced byte for byte across two runs. The 0.5 µs reference still shifts the endpoint by 5.05 mm relative to the 1 µs solve. Four focused tests cover applied impulse signs, offset rotational inertia, incomplete or loaded checkpoints, and failed output or scene construction. |

## Magnitudes and limitations

| Native step | First loaded solve end | Loaded points | First normal impulse sum | COM error at 10 ms | Final COM error |
|---|---:|---:|---:|---:|---:|
| 200 µs | 525.400 ms | 4 | 0.10390 N·s | 2.658 mm | 82.645 mm |
| 20 µs | 525.440 ms | 2 | 0.23083 N·s | 0.198 mm | 73.154 mm |
| 1 µs | 525.426 ms | 2 | 0.01310 N·s | 0.143 mm | 5.052 mm |
| 0.5 µs | 525.4265 ms | 2 | 0.23130 N·s | Reference | Reference |

The incoming physical state is the continuously fine approach. The earlier 50.24 mm discrepancy compared two autonomous runs that already had different approach histories. These new branches isolate how the contact solve responds to one common approach. The stand is stationary and the parcel is free at the matched checkpoint. The partly tilted bottom face and the stand's narrow width make the first supported edge consequential. A single native interval can capture a different fraction of the impact at each resolution. Integrating through the next 10 ms gives a more comparable measure.

Each wrench window ends on the first public boundary at least 10 ms after that branch's first impulse. Error calculations sample the 0.5 µs reference at that same boundary. Normal torque uses the solver's parcel-side COM lever crossed with each applied normal impulse. The native grouped-friction mode does not expose an applied tangential impulse per point. Those fields are null in the records. Net contact impulse follows from the change in COM momentum after subtracting gravity. Net angular impulse is the change in angular momentum computed with the authored body-frame inertia rotated to world axes. This includes the effect of friction. The normal-only torque and net angular impulse can therefore differ.

## Run it

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features \
  -p gz-sim-cli --example moving_grip_catch -- miss target/matched-impact --impact-study
target/cpu-tools/bin/gz-sim-rs --server --replay --web-viewer 11607 target/matched-impact/finer/replay
```

Use a new output directory. The course writes the SDF, matched state, summary and per-tick measurements, including the first loaded native step's pre- and post-impact state. Each branch has a native recording with a 200 µs visual cadence around impact. The browser displays the actual parcel and stand from the SDF. With the downloaded bundle, unpack it in another fresh directory and verify `SHA256SUMS` before running the replay server on a branch's `replay` directory. [Four recorded trajectories and original measurements](missed-impact.tar.xz) · [Original moving catch](moving-grip-catch.md)
