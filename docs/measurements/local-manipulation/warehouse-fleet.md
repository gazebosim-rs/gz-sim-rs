# Swept warehouse sensors on a local CPU

Four moving sensors now detect a deck that passes through the sensor volume between two 10 ms observations. The warehouse runs from the installed Rust example with the ordinary Gazebo world loader, multifidelity backend and Bevy publication schedule. [Open the 100,000-deck run in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11580%2F)

![Three blue moving decks, amber sensors, and small green crossing indicators in gz-web-rs](warehouse-fleet.jpg)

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

WAREHOUSE_RESULTS

Trials used an AMD Ryzen 9 9950X3D on logical CPUs 24–31. Each cell pools two fresh processes with 20 warm-up and 160 measured ticks each. The second repetition reverses the first repetition’s reader and lookup order. Results use nearest-rank percentiles and total simulated time divided by total measured step time. Peak resident memory covers each entire process including SDF loading. The host was shared and timings can vary. The control runs the same per-collider sweep against every body. The archived patch removes only candidate pruning. [Measurements and binary digests](warehouse-fleet.json) · [Per-tick observations and independent checks](warehouse-fleet-evidence.tar.xz)

## Continuity and visualization

At the paused edit boundary, a query first found the deck, then returned no hit after removing its model. Simulation time stayed fixed. A loaded reset restored the deck under its original public identity, and the complete set of public poses and twists after the next tick yielded the same SHA-256 digest as the original 10 ms state. A single-CPU full reader and an eight-CPU sparse reader agreed on that digest and the final state at 1.8 s. Their sensor traces, manifests and replay streams were byte-identical. Both also matched the exhaustive reference replay.

The blue decks show three sampled public poses from the 100,000-deck simulation. Amber bars mark the sensors at the end of each interval and each green indicator rises for a crossing anywhere in that interval. The replay contains the initial paused observation and all 180 advancing ticks through 1.8 s. The second lane triggered at 10 ms, the first joined at 610 ms, and the second cleared at 1.41 s. Chromium’s WebGPU renderer checked all 1,991 displayed poses and shapes, all 181 catalogs and a rewind to zero. [Replay, source trace and browser receipt](warehouse-fleet-view.tar.xz)

WAREHOUSE_COVERAGE
