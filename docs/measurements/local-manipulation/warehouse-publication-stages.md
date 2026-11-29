# Where the 100,000-deck warehouse spends a tick

Public pose updates consumed a median **99.0% of a sparse tick** and **44.0% of a fully observed tick** in the baseline warehouse with eight CPUs sharing the larger last-level cache. Across two affinity masks, twelve fresh Rust release processes ran the same 100,000 moving decks, four swept sensors, 100 Hz IMU, solid ray and 10 ms public clock. When a client read every pose and twist, traversal alone took **1.107 ms** at median. The entire 100× real-time budget is 0.100 ms per tick. [Warehouse setup and native replay](warehouse-fleet.md) · [Raw timings, instrumentation patch and build receipt](warehouse-publication-stages.tar.xz)

![Median times per tick for updating links, models, attachments, dense reads and the complete warehouse tick](warehouse-publication-stages.svg)

| Baseline stage (µs) | Sparse p50 / p95 | Full p50 / p95 |
| --- | ---: | ---: |
| Native backend step | 0.12 / 0.51 | 0.30 / 0.85 |
| Publish link world poses and twists | 175.96 / 493.66 | 247.52 / 370.28 |
| Publish flat models and relative poses | 315.35 / 1,220.81 | 368.13 / 605.86 |
| Publish attached world poses | 232.11 / 772.82 | 275.01 / 399.83 |
| **Three pose publishers combined per tick** | **747.70 / 2,406.52** | **941.37 / 1,336.24** |
| IMU sampling system | 0.55 / 1.43 | 0.99 / 2.25 |
| Four swept sensor queries | 1.18 / 2.98 | 1.96 / 4.17 |
| Sparse reads, ray and assertions outside the schedule | 1.20 / 2.86 | 2.71 / 4.71 |
| Additional dense pose/twist reader | — | 1,107.01 / 1,642.06 |
| **Complete observed tick** | **757.43 / 2,416.45** | **2,121.86 / 2,888.91** |

The profile used the previous review revision `cf2bcc9`. A temporary Rust patch bracketed the existing system bodies and the external reader. The timers observed completion of their scoped Bevy tasks. Component change detection and hierarchy updates ran normally. The combined row first sums the three publication durations within each tick. Percentiles use nearest rank over 480 measured ticks per layout. The share is the median of the 480 within-tick ratios. The complete timer includes Bevy’s scheduling work and the measuring clocks. Each run retained the same gate transitions at ticks 1, 61 and 141.

Trials used logical CPUs 16–23 of a Ryzen 9 9950X3D with a shared 96 MiB L3 cache. Other jobs were active. The earlier warehouse throughput trials used CPUs 24–31, which share a 32 MiB L3 cache. Compare optimized and ordinary builds on the same CPU set when assessing a speedup. These timings establish how the baseline spends its step on this core group.

## What changed with placement?

The same instrumented baseline executable ran three fresh trials per reader with all 32 allowed CPUs. The first measurements above use CPUs 16–23, one hardware thread from each physical core on the larger L3. All-CPU trials used CPUs 0–31, exposing both cache domains and all sibling threads to the scheduler. These two series ran at separate times on the shared host. They show which stages differed. The paired uninstrumented benchmark tests the complete placement policy.

| Median work per tick (ms) | Sparse, all CPUs → one L3 | Full, all CPUs → one L3 |
| --- | ---: | ---: |
| Publish link states | 0.321 → 0.176 | 0.425 → 0.248 |
| Publish models and local poses | 0.485 → 0.315 | 0.696 → 0.368 |
| Publish attached world poses | 0.420 → 0.232 | 0.584 → 0.275 |
| All three publishers on the same tick | **1.232 → 0.748** | **1.709 → 0.941** |
| Read every public pose and twist | — | 1.574 → 1.107 |
| Complete observed tick | 1.255 → 0.757 | 3.296 → 2.122 |

All three publication stages took less time at the median on one L3. The native step stayed below 1 µs at the median in all four configurations. Sparse whole-tick p95 went up from 1.885 to 2.416 ms in these independent traces, while full p95 fell from 4.437 to 2.889 ms. Worker count, thread placement and shared-host load can all affect the results.

## Reproduce

From the physics review checkout, generate the analysis and chart from the retained raw records. The auditor checks the clocks, sensor transitions, layout and nesting of all timers.

```sh
mkdir -p target/warehouse-profile
tar -xJf docs/measurements/local-manipulation/warehouse-publication-stages.tar.xz -C target/warehouse-profile
(cd target/warehouse-profile/evidence && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_publication_cost -- target/warehouse-profile/evidence/timing target/warehouse-profile/stages.svg
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_publication_cost -- target/warehouse-profile/evidence/all-allowed target/warehouse-profile/all-allowed.svg
```

To collect new timings, use a fresh baseline checkout. Execute the commands below from the original review checkout using Bash. Use a fresh output directory or name for each series that should be retained.

```bash
set -eu
profile="$PWD/target/warehouse-profile"
git worktree add --detach "$profile/source" cf2bcc98522b6a40786c979473ec476889eae262
git -C "$profile/source" apply "$profile/evidence/stages.patch"
export CARGO_TARGET_DIR="$profile/build" RUSTC_WRAPPER=
cargo build --release --locked --no-default-features --manifest-path "$profile/source/Cargo.toml" \
  -p gz-sim-cli --example kinematic_gates
mkdir "$profile/repeat"
for entry in sparse-1 full-1 full-2 sparse-2 sparse-3 full-3; do
  taskset -c 16-23 "$CARGO_TARGET_DIR/release/examples/kinematic_gates" --swept \
    --decks 100000 --ticks 160 --reader "${entry%-*}" > "$profile/repeat/$entry.json"
done
cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin warehouse_publication_cost -- "$profile/repeat" "$profile/repeat.svg"
```

For the full allowed-mask series, use CPUs 0–31 and the process order `full-1 sparse-1 sparse-2 full-2 full-3 sparse-3` with a separate fresh directory.
