# Reading the moving warehouse in bulk

The local Rust/Bevy scene can now lend a reader aligned slices of public poses and velocities. At 100,000 moving decks, reading exactly the same world twice on each clock took **1.108 ms** at median through ordinary rows and **0.941 ms** through the new columns. The bulk read finished first on 811 of 960 paired clocks. The full application reached **2.73× real time** using the columns, compared with **2.53×** using an equivalent scalar consumer. The bulk run’s whole-tick p95 was worse. A 100× full-observation warehouse remains open. [Timing records, coverage and native replay](warehouse-bulk.tar.xz)

[![Three moving warehouse decks and swept gate indicators captured in gz-web-rs](warehouse-bulk.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11589%2F)

## Runnable phases 13–24

| Phase | Delivered and checked |
|---:|---|
| 13 | Added `gz_sim_scene::MotionColumns::visit_poses` for an entity, its stable public ID, world pose and local pose. Each callback borrows equal-length slices directly from a Bevy table. |
| 14 | Added independent `visit_velocities` with Bevy entities for the join. Tests include twists on entities without public IDs and on entities missing a pose. |
| 15 | Made the reader honor Bevy’s default entity filters. Tests add a sparse disabling component and a built-in disabled entity. Sparse-filtered queries retain correct membership through the row fallback. |
| 16 | Checked exact row identity and every floating-point bit after table fragmentation, component insertion/removal and direct editing. Inputs include signed zero, subnormal values and a NaN payload. Reads preserve the component change tick. |
| 17 | Reparented a loaded deck visual, changed its local offset, and moved it back between advancing ticks. Both poses matched the ordinary query and their independently calculated translations. |
| 18 | Removed a loaded deck on a paused clock, checked the retired rows, then reset and compared every restored pose by stable public ID. A separate test despawned and replaced a velocity-bearing entity under the same long-lived reader. |
| 19 | Added matching `scalar` and `bulk` CLI consumers. Both consume raw bits of all pose and twist scalars and the corresponding entity keys on every measured tick. They retain the ordinary full and sparse options. |
| 20 | Added an independent Rust timing auditor. It compares every tick’s reductions across processes, checks the analytical twist sum, ray/sensor workload metadata and expected transitions, and rejects missing or corrupted runs. |
| 21 | Ran four interleaved processes per reader at 1,000 and 100,000 decks, with a common CPU mask. Reported complete throughput, p95 and p99 for all four modes. |
| 22 | Ran an additional 960 advancing clocks on the same 100,000-deck world with both readers on each clock. Reversed which reader ran first on alternate ticks and required exact reductions before accepting timings. |
| 23 | Compared the 100,000-deck scalar run on one core with the bulk run on eight cores. The lifecycle digests, sampled trace, every per-tick motion reduction and the complete replay agreed. |
| 24 | Played and rewound the fresh bulk recording in gz-web-rs. Chromium verified all 181 frames, 1,991 displayed body poses and shapes, 181 lifecycle catalogs and reset to zero. Verified changed-line and region coverage. |

## Read from Rust

Construct one reader per Bevy world. The callback runs while the world is borrowed. Each pose batch has equal-length entity, public-ID, world-pose and local-pose columns. The clock and order of observation are the caller’s choice. Entity identities connect the velocity stream to pose rows. No persistent copy or extra publication system is installed. The CPU reader observes the existing public f64 components, including companion entities without velocities. [Implementation](../../../crates/gz-sim-scene/src/motion_columns.rs)

```rust
let mut motion = gz_sim_scene::MotionColumns::new(sim.world_mut());
motion.visit_poses(sim.world(), |entities, ids, world_poses, local_poses| {
    // Row i of each slice belongs to entities[i].
    consume_poses(entities, ids, world_poses, local_poses);
});
motion.visit_velocities(sim.world(), |entities, velocities| {
    consume_twists(entities, velocities);
});
```

## Benchmark

The workstation was a Ryzen 9 9950X3D. Every run used CPUs 0–7 in one L3 domain, the 4 m grid, 10 ms public tick, four swept gates, an IMU and a ray. Each of the 32 processes advanced 20 warmup ticks and 240 measured ticks. At the larger scale the reader visited 400,002 identified pose pairs and 100,000 twists. The standard `full` option consumes ordinary pose/twist rows and `sparse` samples three links. The two new options calculate the same reductions for an apples-to-apples numerical comparison. Pooled p95 and p99 use nearest rank. RTF divides total simulated time by total timed wall time.

| Decks | Reader | Real-time factor | Total tick p95 | Total tick p99 |
|---:|---|---:|---:|---:|
| 1,000 | Scalar reductions | 170.34× | 76.2 µs | 82.1 µs |
| 1,000 | Bulk reductions | 190.10× | 61.0 µs | 73.9 µs |
| 1,000 | Existing full | 178.60× | 64.3 µs | 81.2 µs |
| 1,000 | Sparse | 217.37× | 56.5 µs | 65.2 µs |
| 100,000 | Scalar reductions | 2.53× | 8.45 ms | 11.18 ms |
| 100,000 | Bulk reductions | 2.73× | 11.52 ms | 22.49 ms |
| 100,000 | Existing full | 1.83× | 15.35 ms | 27.72 ms |
| 100,000 | Sparse | 4.83× | 5.52 ms | 9.11 ms |

In the separate-process 100,000-deck runs the median reader cost fell from 1.567 to 0.951 ms. The bulk mode’s whole-tick throughput ranged from 1.11× to 6.39× across its four runs. Other jobs were active. The same-world control reduces this confound by measuring each reader on the same state in immediate succession. Across four independent processes, scalar and bulk read p95 were 2.161 and 1.931 ms, and p99 were 3.372 and 2.914 ms. With bulk going first its read p95 was 2.066 ms compared with 2.019 ms for scalar going second. With scalar going first its p95 was 2.204 ms compared with 1.736 ms for bulk going second. These controls qualify the numerical reader and show order and host-load sensitivity in its tail.

## Reproduce and view

From the extracted Linux preview use a fresh output directory. The audit tool and end-to-end tests run from the Rust source checkout.

```sh
taskset -c 0-7 ./bin/kinematic_gates --swept --decks 100000 --ticks 160 \
  --reader bulk --check-lifecycle --replay warehouse-bulk-run > warehouse-bulk-run.json
./bin/gz-sim-rs --server --replay --web-viewer 11589 warehouse-bulk-run/replay
```

Serve gz-web-rs on port 8082 and press **Play**. The blue decks sample the fleet. Yellow bars mark the four moving gate endpoints and a raised green indicator records an occupied swept gate. The recording and trace matched the previously shipped warehouse replay byte for byte. [Open the running viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11589%2F) · [Frontend setup](../../LOCAL_CPU_MVP.md#watch-the-recordings)

```sh
export RUSTC_WRAPPER=
mkdir -p target/bulk-observations
tar -xJf docs/measurements/local-manipulation/warehouse-bulk.tar.xz -C target/bulk-observations
(cd target/bulk-observations/warehouse-bulk && sha256sum --quiet -c SHA256SUMS)
cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_bulk -- target/bulk-observations/warehouse-bulk/timing
taskset -c 0-7 cargo test --release --locked --no-default-features -p gz-sim-cli \
  --example kinematic_gates compare_reader_cost_on_the_same_live_world -- --ignored --nocapture
```

Nine example regressions and strict Clippy passed. Against the preceding `b8eb56e` baseline, Linux LLVM instrumentation reached 115/115 changed executable lines and 194/195 mapped regions across the installed example and reusable scene reader. The standalone timing auditor reached 76/76 executable lines and 169/171 mapped regions when replaying the timing series and 21 rejected inputs. The next warehouse improvement should target the public pose writes and separately retest complete tick latency under reserved CPU capacity.
