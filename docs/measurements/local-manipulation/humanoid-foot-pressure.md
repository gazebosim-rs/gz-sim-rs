# Where the humanoid carries its weight

The humanoid walks from the floor onto a 5 mm platform. An 80 ms sideways push of 60 N hits its chest while the right foot is in the air. This comparison holds the controller at 1 kHz. One run refines contact during threatened weight transfers. The other takes four 0.25 ms contact steps every millisecond, starting at world load.

Both robots recovered and completed all four placements. Their right feet landed only 1 ms apart, but they carried the load differently later in the stride. At 5.500 s the right foot placed 2.25 N onto the platform in the adaptive run and 123.14 N in the fine run. Its center of pressure was 75.5 mm farther back along the course in the adaptive run. The body regained sustained forward motion 258 ms later.

| Measurement | Adaptive transfer | Continuous fine |
|---|---:|---:|
| Right foot first loaded platform | 3.581 s | 3.582 s |
| Sustained forward motion resumed | 5.409 s | 5.151 s |
| Right foot floor / platform load at 5.500 s | 304.61 / 2.25 N | 219.83 / 123.14 N |
| Right foot pressure center, world X at 5.500 s | −52.36 mm | +23.09 mm |
| Native solves over 30 s | 37,050 | 120,000 |

The audit reconstructed the centers from 496,701 adaptive and 1,702,539 fine contact-point records. Between push onset and 7 s, the 95th-percentile horizontal center difference in sole coordinates was 59.7 mm on the left and 125.3 mm on the right, comparing only milliseconds when that foot carried more than 1 N in both runs.

Both simulations start from the same world, with the fine run using smaller contact steps from time zero. By push onset the centers of mass were already 1.54 mm apart. The differences reflect the entire trajectory. The table reports vertical load averaged over the same 1 ms interval in each run.

[Watch the adaptive run](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11864%2F) · [Watch the fine run](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11865%2F) · [View the comparison image](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.5/foot-pressure.jpg)

## What the markers measure

Each foot has its own marker. The sensor records the world coordinates of the fixed support contact point and the upward component of its compressive normal impulse after each native solve. Within each public millisecond it averages those points using their upward impulses as weights. A foot with zero upward impulse has no marker. When the sole bridges the floor and raised platform, the marker can lie between the two surfaces. This is a center of normal loading across those contacts. The calculation excludes tangential friction forces. The solver permits small contact penetrations, so the recorded anchor height can sit slightly below the rendered floor.

## Reproduce the comparison

Use the following commands from the extracted Linux package, with fresh output directories. The Rust audit reads both trials, including the per-contact evidence. The regular 1 ms trace, SDF and outcome are also retained.

```sh
./bin/humanoid_terrain adaptive --continuous --reference-substeps 4 --push-n=-60 --auto-transfer --foot-pressure
./bin/humanoid_terrain fine --continuous --reference-substeps 4 --push-n=-60 --foot-pressure
./bin/humanoid_foot_pressure adaptive fine > comparison.json
./bin/gz-sim-rs adaptive/replay --server --replay --web-viewer 9002
```

From source, build `humanoid_terrain` using `RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain`. The audit builds with `RUSTC_WRAPPER= cargo build --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml --bin humanoid_foot_pressure`.

For playback, open gz-web-rs on port 8082 and connect to the replay server on port 9002. To see continuous fine simulation, serve `fine/replay` with the same command. [Open local playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) · [Download both recordings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.5/foot-pressure-replays.tar.zst)
