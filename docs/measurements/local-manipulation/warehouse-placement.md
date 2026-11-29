# Run the warehouse on cores that share a cache

At 100,000 decks, the fully observed warehouse advanced **5.49 seconds of simulation per wall second**, up from **2.77** in matched trials on the same Ryzen 9 9950X3D. The complete step’s p95 fell from 4.53 to 2.54 ms. An opt-in Linux switch places Bevy’s workers on separate physical cores sharing one L3 cache. The collision queries, physics step, public components and sensors use their ordinary implementations. [Pose-publication stage profile](warehouse-publication-stages.md) · [All timing trials](warehouse-placement-timings.tar.xz)

[![Three sampled warehouse decks and four swept sensors in gz-web-rs](warehouse-placement.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11584%2F)

## Run and view

The selector examines the CPUs already allowed to this process. It chooses the L3 domain containing the most accessible physical cores, then the largest cache, then the lowest eligible CPU for a tie. It chooses one allowed hardware thread from each core and applies the mask before the simulation starts its worker pool. On machines that cannot report an unambiguous L3 data cache, an explicit placement request returns an error. Omitting the switch uses the inherited Linux scheduling policy. The example prints its chosen CPUs and cache capacity to stderr. [Installed preview instructions](../../LOCAL_CPU_PACKAGE.md#transfer-cloth-run-a-warehouse-and-inspect-humanoid-landings)

```sh
export RUSTC_WRAPPER=
cargo run --release --locked --no-default-features -p gz-sim-cli --example kinematic_gates -- \
  --prefer-shared-cache --swept --decks 100000 --ticks 160 --reader full \
  --check-lifecycle --replay target/warehouse-placed
cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  --server --replay --web-viewer 11584 target/warehouse-placed/replay
```

Use a fresh recording directory. Serve gz-web-rs on port 8082 and press **Play**. Three blue decks sample the fleet. Amber bars mark the four sensor endpoints and each green indicator rises when a deck crosses that sensor during the tick. A ready-made replay is included in the checks archive. [Open the viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11584%2F) · [Download the replay and verification receipts](warehouse-publication-checks.tar.xz)

## Throughput and latency

Both configurations used the exact same release executable. The ordinary command inherited all 32 logical CPUs. The new option selected CPUs 0–7 sharing 96 MiB of L3. Each process loaded the same fixed-density scene, warmed up for 20 ticks, then advanced 240 timed 10 ms ticks. The full reader consumes 400,002 pose pairs and 100,000 twists at the largest scale. The sparse reader samples three links. Both modes run four swept sensor queries, an IMU and a ray. Elapsed times include the actual reads. Startup, recorded output and lifecycle hashing are outside these timing trials. [Workload and geometric tolerances](warehouse-fleet.md)

| Decks | Reader | Real-time factor, ordinary → placed | Complete step p95, ordinary → placed | Complete step p99, ordinary → placed |
| ---: | --- | ---: | ---: | ---: |
| 100,000 | Full | 2.77× → **5.49×** | 4.532 → **2.543 ms** | 6.736 → **3.404 ms** |
| 100,000 | Sparse | 5.70× → **8.07×** | 2.889 → **3.053 ms** | 4.191 → **5.999 ms** |
| 1,000 | Full | 194.27× → 164.02× | 56.9 → 77.5 µs | 71.3 → 91.2 µs |
| 1,000 | Sparse | 233.69× → 236.87× | 48.7 → 45.8 µs | 62.3 → 55.6 µs |

There were four independent process pairs per large-scene reader, with alternating execution order and 960 measured ticks per configuration. Every pair improved mean throughput for both readers. The smaller-scene results pool two pairs. An additional two pairs per reader started both commands already restricted to CPUs 0–7. The mask stayed identical and elapsed times still varied, particularly in the full-reader tail. Other jobs were active on the workstation. Placement changes the worker count, available cores and cache locality together. The earlier 2.49× full-reader result used a different eight-core mask. [Individual trials and affinity controls](warehouse-placement-timings.tar.xz)

The stage profile separately timed the body, model and attachment writes and the external reader. A full read on the larger cache took 1.107 ms at median, on its own exceeding the 0.100 ms complete-step budget for 100×. We also tested pairing attachment writes, exploiting aligned parent rows and specializing flat translation arithmetic. None consistently improved both reader modes and tail latency on the tested masks. The ordinary pose publisher remains in production. [Stage timings](warehouse-publication-stages.md) · [Experimental changes and timings](warehouse-placement-timings.tar.xz)

To benchmark another host, run the following with a fresh output directory. Both executable arguments intentionally refer to the same binary. The Rust tool passes the placement switch to the second run and verifies the public clocks, population and sensor transitions before pooling the timings.

```sh
export RUSTC_WRAPPER=
cargo build --release --locked --no-default-features -p gz-sim-cli --example kinematic_gates
exe="${CARGO_TARGET_DIR:-target}/release/examples/kinematic_gates"
cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_pair -- "$exe" "$exe" target/warehouse-timings 100000 240 4 --prefer-shared-cache
```

## Physics, reset and browser checks

The candidate matched the baseline for 4,084,906 world poses, 4,084,906 local poses and 1,021,209 velocities, including floating-point bits, Bevy change flags and absolute change ticks. An 8,193-deck case checked every clock through tick 24, including direct edits, reparenting, fragmented component tables, removal and reset. The 100,000-deck case checked full state at five advancing clocks and the initial, paused and reset boundaries. Single-core and eight-core runs reproduced the same sensor trace and native archive. Chromium displayed all 181 frames, verified 1,991 poses and shapes and rewound to time zero. All six warehouse regression tests and strict Clippy passed. Linux LLVM coverage reached 88/89 changed executable lines (98.88%) and 197/207 changed mapped regions (95.17%) for the installed CLI example. [Differential probes, replay and coverage](warehouse-publication-checks.tar.xz)

The documented install recipe was run from a clean upstream checkout at `f384c7ef3cbaa38ead3ce9fdee8bb89db5ca53a5`. An unprivileged Ubuntu 24.04 container with networking disabled verified the package checksums. With only CPUs 0–15 available, both installed reader modes selected CPUs 0–7, reproduced the packaged frames and sensor trace byte for byte, and restored the original digest after paused removal and reset. The Linux preview archive SHA-256 is `dad513eb91ec44d21b987e1ea7bfcda488a37aef7c252f7bc6b9caacdec68712`. Official release qualification remains open. [Build the preview](../../LOCAL_CPU_MVP.md#build-the-installable-preview) · [Hosted checks for the package source](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46276658187)

The warehouse still falls short of 100× at this scale. A future warehouse iteration can test a more compact representation for bulk pose reads. The next local robot phase follows the humanoid through the 60 N disturbance to isolate why it falls with ordinary contact resolution. [Release roadmap](../../PHYSICS_RELEASE_ROADMAP.md)
