<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Which way does the missed parcel tip?

The parcel's first sideways kick reverses when its incoming motion is reflected. Much later, the two copies sometimes leave the stand at different times and hit the same side of the tray. The thin stand makes this almost balanced drop a poor test of exact final placement. [Watch the measured approach](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11615%2F) · [Watch its reflection](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11616%2F)

![Four gz-web-rs front views at 1.44 s. The measured pair lands on the same side and the overhanging pair lands on opposite sides.](parcel-mirror-impact.jpg)

## What was held fixed

The full articulated gripper executes the same 2,625 public ticks and 1 µs native approach. At 525 ms the 200 g parcel is airborne. Neither receiving surface has a cached native point or impulse seed. The last approach solve finishes before the state edit, and Bevy then publishes the edited body pose on that same tick. The authored contacts, gravity, offset mass, held actuator commands and 200 µs public clock are retained. All runs finish at 1.44 s. [Earlier matched impact and independent first-touch calculation](missed-catch-release.md)

The stand is symmetric across world Y = 0. Reflection negates Y position and COM velocity, negates X and Z angular velocity, and changes the signs of the quaternion's X and Z components. Seven independent lanes exercise the measured state and its reflection, a 20 mrad roll with 25 mm/s transverse speed and 0.5 rad/s added roll rate and its reflection, an exactly centered state with transverse motion removed once at release, and a pair starting with the tilted COM 4 mm past the outer transverse stand edge. From the checkpoint onward every parcel can translate and rotate in all three dimensions. [Watch the overhanging parcel tumble](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11617%2F) · [Watch the reflected tumble](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11618%2F)

## Where the paths separate

At 0.5 µs, the first loaded interval ends at 525.4265 ms. On the stand's +13 mm X edge, the two native points close to Y = ±10 mm receive 0.115708 and 0.115588 N·s. The reflected parcel swaps those magnitudes. Its sideways impulse changes from +0.000063719 to −0.000063719 N·s and its roll impulse changes from −0.0000004172 to +0.0000004172 N·m·s. At 525.4490 ms the next loaded solve reaches the opposite X edge. It delivers −0.0034564 N·s sideways on the measured approach.

At 576.4 ms the measured parcel receives zero stand impulse over one 200 µs public tick while its mirror still receives 0.001704 N·s vertically. When they hit the tray at 679.4890 and 679.1295 ms, both first solver anchors lie on the negative-Y side and both parcels receive positive transverse impulses, +0.02032 and +0.07309 N·s. This locates the failed reflection in the evolving stand contact before the tray amplifies it. The frozen solver anchors describe the native constraints and can lie outside the geometric surface.

The raw trace records every loaded native interval in the first millisecond on each support. Each row contains signed world-normal impulses and frozen COM lever arms for the named support. The net linear impulse is the change in parcel COM momentum after subtracting gravity. Net angular impulse is the change in world angular momentum about its COM, using the rotated authored inertia. These net quantities include every contact in that interval. Grouped friction supplies no per-witness tangential impulse, which appears as null. The public trace covers every tick after the split and continues across loss and reacquisition. [Measurements for all clocks and controls](parcel-mirror-impact.json) · [Native traces, state files and replays](parcel-mirror-impact.tar.xz)

## What improved with more solver passes?

The added fixed-time sweeps helped at one clock and hurt at another. The one-pass, 1 µs and 0.5 µs measured replays each reproduced the earlier matched run byte for byte. From the identical incoming state, the measured 0.5 and 0.25 µs trajectories finished **82.50 mm apart**. Fine-clock agreement on the final location is still open for this balanced approach. A next experiment can branch just before a load-bearing edge releases and compare the new feature, contact time, and applied impulse against an independent finite-box calculation.

The following values are 3D distances between one resting COM and the reflected resting COM of its partner. The comparison includes the displacement in X and Z.

| Native interval | Early PGS passes | Measured drop | Centered tilt | Tilted overhang |
|---:|---:|---:|---:|---:|
| 1 µs | 1 | 75.289 mm | 0.037 mm | 1.036 mm |
| 1 µs | 8 | 7.638 mm | 0.025 mm | 0.095 mm |
| 0.5 µs | 1 | 75.021 mm | 0.039 mm | 0.016 mm |
| 0.5 µs | 8 | 78.460 mm | 0.040 mm | 0.140 mm |
| 0.25 µs | 1 | 5.922 mm | 0.022 mm | 0.162 mm |
| 0.25 µs | 8 | 75.167 mm | 0.076 mm | 0.067 mm |

The 20 µs stress run with eight early sweeps hit a different failure. Its initially centered parcel touched a returning jaw after reaching the tray. The study rejected the comparison at 1.0658 s because the gripper had become a third source of impulse. All six fine-clock comparisons above completed with zero jaw load after the split.

The independent Rust reader checked 6,090 parcel poses after the split across all 42 recordings, including the exact edited pose at 525 ms. It measured zero position and orientation difference. In the gz-web-rs front view, four complete 198-frame recordings passed 4,752 body pose and shape checks and rewound to time zero. Ten focused Rust tests passed. LLVM covered 258/264 changed executable lines (97.73%) and 482/502 changed mapped regions (96.02%) in the installed example and its support modules.

## Repeat the experiment

Use a fresh directory for each run. Eight passes repeat the biased contact solve at fixed times from the cut through the first public boundary at least 1 ms after first stand loading. All lanes retain four temporal iterations, the requested native contact refresh rate, and the ordinary settings afterward.

```sh
RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example moving_grip_catch --bin gz-sim-rs
for steps in 200 400 800; do
  for passes in 1 8; do
    target/release/examples/moving_grip_catch miss "target/mirror-${steps}-${passes}" \
      --mirror-study --mirror-steps "$steps" --mirror-pgs "$passes"
  done
done
target/release/gz-sim-rs --server --replay --web-viewer 11615 target/mirror-400-1/measured/replay
```

Use the same server command with another port and lane to compare replays in separate browser tabs. With the downloadable archive, verify `SHA256SUMS` from its extracted root. The 0.5 µs, one-pass group contains all seven recordings and their native measurements.
