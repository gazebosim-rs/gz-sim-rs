# Swept warehouse sensors on a local CPU

Four moving sensors now detect a deck that passes through the sensor volume between two 10 ms observations. The warehouse runs from the installed Rust example with the ordinary Gazebo world loader, multifidelity backend and Bevy publication schedule. [Open the 100,000-deck run in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11580%2F)

![Three blue moving decks, amber sensors, and small green crossing indicators in gz-web-rs](warehouse-fleet.jpg)

The follow-up measured each publication stage and compared ordinary worker placement with an opt-in shared-cache run. [Publication profile, placement benchmarks and replay](warehouse-placement.md)

## Run it

With the preview installed, run the following commands. The second command writes a recording into a fresh directory. Serve the gz-web-rs frontend on port 8082. [Package and frontend setup](../../LOCAL_CPU_MVP.md)

```sh
kinematic_gates --swept --decks 100000 --ticks 160 --reader full --check-lifecycle
kinematic_gates --swept --decks 100000 --ticks 160 --reader sparse --replay warehouse-run
gz-sim-rs --server --replay --web-viewer 11580 warehouse-run/replay
```

The first trial can also run directly from the source tree.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli \
  --example kinematic_gates -- --swept --decks 100000 --ticks 160 --reader full --check-lifecycle
```

The supplied recording can be viewed independently.

```sh
mkdir -p target/warehouse-view
tar -xJf docs/measurements/local-manipulation/warehouse-fleet-view.tar.xz -C target/warehouse-view
gz-sim-rs --server --replay --web-viewer 11580 target/warehouse-view/replay
```

## Workload

The 1 m × 1 m × 0.2 m prescribed decks occupy square cells with 4 m spacing. Each moves at 0.25 m/s. The four 0.1 m × 0.8 m × 0.3 m sensors sweep 2.1 m across their lanes per advancing tick, reversing on alternate ticks. A lane-centered deck can trigger a sensor even when both sampled endpoints are clear. These are geometric trigger crossings. There are zero dynamic payloads and zero contact impulses in this workload. [Separate loaded contact benchmark](fleet-native-cost.md)

Both layouts publish every public pose. The sparse reader samples three link identities, local/world poses and twists, a 100 Hz IMU and a vertical solid ray. The full reader additionally reads all 400,002 public pose pairs and 100,000 twists at 100,000 decks. Four swept queries are charged to both readers and both populations. A separate calculation solves the crossing interval against the analytic deck trajectories and checks every returned body ID.

The backend queries current collider world-axis-aligned bounds against a linearly translating sensor box. It includes the endpoints, rejects nonfinite bounds, and returns sorted unique body IDs. The indexed path searches the swept envelope in the fleet’s existing spatial tree, then checks simultaneous overlap along all three axes for each candidate. This rejects false hits in the empty corners of a diagonal sweep. For arbitrary collider rotations the bounds can contain empty space. The fixture converts moving sensors into each uniformly translating fleet’s end-of-tick frame. Independently accelerating or rotating bodies need their own motion history for continuous collision detection.

## Performance

At the authored 10 ms timestep, 100× real time allows 0.10 ms wall time per tick. The indexed 1,000-deck scene exceeded this target with either reader. At 100,000 decks the scene ran at 2.89× with sparse observation and 2.49× with full observation. Reaching 100× requires average complete steps to run 34.6 and 40.2 times faster respectively. Peak resident memory was 4.47 GiB in both large runs.

| Decks | Reader | Lookup | Whole step p50 / p95 / p99 (ms) | Four swept queries p50 (µs) | Mean real-time factor | Peak RSS (MiB) |
|---:|---|---|---:|---:|---:|---:|
| 1,000 | sparse | exhaustive | 0.134 / 0.156 / 0.180 | 91.05 | 74.11× | 57 |
| 1,000 | sparse | indexed | 0.040 / 0.047 / 0.059 | 0.30 | 241.92× | 57 |
| 1,000 | full | exhaustive | 0.141 / 0.158 / 0.189 | 87.11 | 69.84× | 57 |
| 1,000 | full | indexed | 0.051 / 0.061 / 0.071 | 0.32 | 189.83× | 57 |
| 100,000 | sparse | exhaustive | 77.392 / 116.367 / 132.117 | 73727.05 | 0.12× | 4,582 |
| 100,000 | sparse | indexed | 2.931 / 6.756 / 10.609 | 3.18 | 2.89× | 4,582 |
| 100,000 | full | exhaustive | 74.685 / 84.434 / 91.598 | 70070.42 | 0.13× | 4,582 |
| 100,000 | full | indexed | 3.761 / 5.829 / 7.524 | 4.00 | 2.49× | 4,582 |

At 100,000 decks, candidate pruning reduced the median cost of four swept queries from 73.73 ms to 3.18 µs with sparse observation and from 70.07 ms to 4.00 µs with full observation. The indexed queries take a small fraction of the remaining step budget. The next step is to profile physics-to-ECS publication at fixed sensor demand against the 0.10 ms budget. The sparse reader had a higher p95 than the full reader in this sample. The shared-host trials do not establish a consistent reader ordering for tail latency.

Trials used an AMD Ryzen 9 9950X3D on logical CPUs 24–31. Each cell pools two fresh processes with 20 warm-up and 160 measured ticks each. The second repetition reverses the first repetition’s reader and lookup order. Results use nearest-rank percentiles and total simulated time divided by total measured step time. Peak resident memory covers each entire process including SDF loading. The host was shared and timings can vary. The control runs the same per-collider sweep against every body. The archived patch removes only candidate pruning. [Measurements and binary digests](warehouse-fleet.json) · [Per-tick observations and independent checks](warehouse-fleet-evidence.tar.xz)

## Continuity and visualization

At the paused edit boundary, a query first found the deck, then returned no hit after removing its model. Simulation time stayed fixed. A loaded reset restored the deck under its original public identity, and the complete set of public poses and twists after the next tick yielded the same SHA-256 digest as the original 10 ms state. A single-CPU full reader and an eight-CPU sparse reader agreed on that digest and the final state at 1.8 s. Their sensor traces, manifests and replay streams were byte-identical. Both also matched the exhaustive reference replay.

The blue decks show three sampled public poses from the 100,000-deck simulation. Amber bars mark the sensors at the end of each interval and each green indicator rises for a crossing anywhere in that interval. The replay contains the initial paused observation and all 180 advancing ticks through 1.8 s. The second lane triggered at 10 ms, the first joined at 610 ms, and the second cleared at 1.41 s. Chromium’s WebGPU renderer checked all 1,991 displayed poses and shapes, all 181 catalogs and a rewind to zero. [Replay, source trace and browser receipt](warehouse-fleet-view.tar.xz)

The scoped LLVM check covered 223/223 changed executable lines and 451/464 regions (97.20%) across the affected engine and fixture sources relative to `696be5d`. Coverage used the release CLI, its four example tests, native ray/overlap unit tests and the unsupported-backend control. The scene suite also checked every moving deck in a partially filled column. Strict Clippy passed for the fleet example and scene regression targets.
