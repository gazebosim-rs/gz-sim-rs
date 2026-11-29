<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Publishing moving warehouse decks in one pass

At 1,000 decks the ordinary full Bevy reader advanced **181 seconds of simulation per wall second** with fused publication, up from 158. Its p95 tick fell from 85.8 to 67.7 µs. At 100,000 decks the same reader slowed from **4.43× to 4.16×** and p95 rose from 3.02 to 3.68 ms. Fusion is an opt-in local CPU policy. [Timings, source patch and replay](warehouse-publish-course.tar.xz)

[![A moving deck entering a swept warehouse gate in gz-web-rs](warehouse-publish-course.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11603%2F)

## Run and view

From the review checkout, use an unused output directory. With the CPU preview installed, invoke its `kinematic_gates` executable with the same arguments. In either case, the local viewer accepts the replay directory.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example kinematic_gates -- \
  --swept --decks 1000 --ticks 160 --reader bulk --fused-publication \
  --check-lifecycle --replay target/warehouse-publish-replay
gz-sim-rs --server --replay --web-viewer 11603 target/warehouse-publish-replay/replay
```

The linked gz-web-rs scene samples three decks and four gates from the 1,000-deck run. The browser checked 1,991 body poses and shapes across 181 frames, checked the catalog on every frame and reset to zero. The physics ran on a 10 ms clock with the four swept sensors, a 100 Hz IMU and a solid ray. Browser replay is outside the performance timer.

## Twelve local development phases

| Phase | Work and result |
|---|---|
| 75. Locate the publication cost | Clock the actual Bevy writes for links, hierarchies and attachments. Independent instrumented runs also time the external reduction of every public transform and velocity. |
| 76. Select the schedule | Add `WorldRuntimeOptions::fused_fleet_publication` and `kinematic_gates --swept --fused-publication`. The ordinary schedule is the default. The option applies to a local multi-fidelity rigid world. |
| 77. Publish the native link | Each worker reads the native state once and writes the public world pose, angular velocity and link-origin linear velocity. The ordinary and fused paths share the center-of-mass offset calculation. |
| 78. Join canonical frames | Use the same row to compute the model pose, model-relative pose and link-relative pose. Count both query populations and check the full public link identity, model entity and root parent. |
| 79. Handle small fleets | Run one contiguous serial pass at 1,000 decks. The ordinary row reader and the dense reader both accelerated in the complete measured tick. |
| 80. Handle parallel fleets | Scope workers over disjoint whole-table slices above the existing 8,192-row threshold. On a single worker the same calculation stays serial. A partial mismatch restarts publication through the ordinary systems. |
| 81. Exercise mixed and static scenes | Compare every public pose, twist and per-tick changed flag against an independent ordinary world. A static floor alone and freely falling links landing on it exercised fallback. Offset mass centers and rotated link and visual frames exercised the joined path. |
| 82. Break the expected hierarchy | Reparent links and models, split component tables, inject stale poses and twists, supply a second root, and replace a canonical link. The fallback reconstructed every public row, including a failure after 8,100 valid rows in an 8,193-link scene. |
| 83. Remove and restore a deck | Remove a model while paused, confirm disappearance from the swept native query and restore the original world. SHA-256 covers ordered identities, both poses and all six twist components. Reset reproduced the first advancing digest at both sizes. |
| 84. Verify dense and sparse observers | Four 240-tick trials per policy and size retained all gate transitions. Every measured full-field reduction matched the ordinary run. Separate lifecycle recordings also matched byte for byte at the two sizes. |
| 85. Decide whether to enable fusion | Measure complete ticks with a sparse client, an ordinary full reader and a column reader consuming every field. Large-world tail latency and throughput favor keeping the policy opt-in. |
| 86. Deliver playback | Retain the scene, whole-tick and stage samples, topology, clocks, code coverage and regeneration commands in a checked archive. The WebGPU viewer played and rewound the generated public states. |

Bevy marks the same published components changed even when values repeat. The comparison clears change trackers before each commit and checks changes per entity. Bevy assigns its numerical internal ticks to individual system invocations. The policy groups several writes into one invocation.

## Complete observed tick

Four new release processes per cell ran on Linux logical CPUs 0–7 of a Ryzen 9 9950X3D. Each warmed up for 20 ticks and timed the next 240. The order within four paired rounds was ordinary first, fused first, fused first, ordinary first. Percentiles use nearest rank over 960 ticks. The speed is the total 9.6 simulated seconds divided by the sum of measured whole-tick durations. Setup, opening the UI and reset checks have separate receipts. Other work continued on the shared machine, so the archive also retains the four individual results per cell.

| Decks | Reader | p50, µs ordinary → fused | p95, µs | p99, µs | × real time |
|---:|---|---:|---:|---:|---:|
| 1,000 | Sparse | 48.8 → 43.7 | 65.5 → 56.7 | 75.6 → 65.6 | 195.0 → 215.6 |
| 1,000 | Full Bevy rows | 59.3 → 53.0 | 85.8 → 67.7 | 94.3 → 76.9 | 157.8 → 181.3 |
| 1,000 | Full field reduction by column | 54.6 → 50.0 | 70.5 → 66.1 | 80.5 → 76.7 | 176.4 → 190.8 |
| 100,000 | Sparse | 812 → 741 | 1,638 → 1,754 | 2,174 → 3,348 | 10.79 → 10.89 |
| 100,000 | Full Bevy rows | 2,117 → 2,231 | 3,023 → 3,680 | 4,660 → 4,894 | 4.43 → 4.16 |
| 100,000 | Full field reduction by column | 1,821 → 1,890 | 2,923 → 3,295 | 5,375 → 6,031 | 4.99 → 4.75 |

The full-row reader passes each ID, world pose, local pose and twist through an optimization barrier. The column reader separately reduces every field and both entity identities into integer checksums. Both traversed 400,002 poses and 100,000 twists for the large scene. The sparse reader samples three decks. Each mode executes the same complete physics, public component publication and sensor checks. [Reader definitions](warehouse-bulk.md)

## Measured cost of writing the components

A separate build timed entry to return of each system, including completion of its scoped workers. Three 240-tick process pairs per size kept the full column reader active. Each published value below is the distribution of the **sum on the same tick**. The clocks are excluded from the production executable.

| Decks | Component write p50, µs ordinary → fused | Write p95, µs | Write p99, µs | Read every field p50, µs |
|---:|---:|---:|---:|---:|
| 1,000 | 45.6 → 39.0 | 58.7 → 49.9 | 69.2 → 58.2 | 5.22 → 5.09 |
| 100,000 | 706 → 691 | 1,226 → 1,055 | 2,098 → 1,187 | 711 → 770 |

At 100,000 decks, median link and hierarchy publication together fell from 474 to 452 µs, while attached-pose publication rose from 210 to 226 µs. The full public read then cost more. Its extra time exceeded the median write saving. The next large-fleet experiment should evaluate the layout of the public fields with both writers and readers active.

## Verify the receipts

```sh
mkdir -p target/warehouse-publish-proof
tar -xJf docs/measurements/local-manipulation/warehouse-publish-course.tar.xz -C target/warehouse-publish-proof
(cd target/warehouse-publish-proof/evidence && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_publish_course -- target/warehouse-publish-proof/evidence/timing
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_publish_course -- target/warehouse-publish-proof/evidence/profile/timing --profile
```

The readback rejects inconsistent inventories, clocks, transitions, native publication routes, incomplete reductions and divergent per-tick results. The archive contains the exact instrumentation patch for this source and a shell driver to run fresh paired trials. The two audit tests and strict Clippy passed. The instrumented local scene library passed 388 tests. Changed production and installed-example coverage was **151/152 executable lines (99.34%)** and **235/236 regions (99.58%)**. The unexecuted region propagates a scene construction error in the warehouse example. The fused publication module covered all 94 lines and 170 regions. These are scoped coverage measurements. [Raw records and browser receipt](warehouse-publish-course.tar.xz)
