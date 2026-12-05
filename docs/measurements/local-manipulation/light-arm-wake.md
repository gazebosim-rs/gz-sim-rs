# Waking the parked arm after a light parcel is placed

The arm placed a 100 g or 200 g parcel, returned to the empty pickup station, and parked at 31.032 s. Removing the loaded shelf while paused at 31.282 s woke the arm before the next physics solve. The parcel began falling on that solve. When the shelf remained in place it continued to support the full weight, and the next pickup command woke the arm at 31.532 s.

The arm already performed this sequence in v0.1.3. Its reference check reported velocity differences but accepted a 0.5 m/s error in the first resumed parcel velocity. The check now rejects a first-wake parcel velocity difference above 0.000001 m/s, requires the observed link states, arm momenta and contact impulses to match at entry to standby, and checks link velocities and contact impulses across the recorded interval. The reset option restores the removed models and repeats the task on the same simulation, comparing the outcome, command history and a digest of every recorded handoff sample. Both lanes receive the same actuator commands and workcell edits; only the adaptive lane parks the five arm links. The parcel remains dynamic.

| Measurement | Shelf removed while paused | Shelf kept in place |
|---|---:|---:|
| Parked 1 ms solves in the adaptive run | 250 | 500 |
| First resumed solve ends | 31.283 s | 31.533 s |
| Shelf force on first resumed solve, 100 g / 200 g | 0 / 0 N | 0.981 / 1.962 N |
| Vertical parcel velocity after that solve | −9.81 mm/s | 0 mm/s |
| Largest link-center difference from continuous dynamics | 2.08 µm | 2.83 µm |
| First resumed arm mount impulse difference | 0.290 mN·s | 0.508 mN·s |
| Matched post-placement solves per pair | 13,782 | 14,032 |

The last upward shelf impulses before removal were 0.000981 and 0.001962 N·s, respectively. In both lanes the shelf and finger impulses fell to zero on the first unsupported solve. The parcel trajectories matched throughout, including the 192.4 mm drop by 31.480 s. The mount impulse was calculated from the change in total arm momentum over the 1 ms solve after accounting for gravity. Its small discrepancy is included above.

## Run the comparison

From the extracted Linux package, run the reference first. Each command needs new output paths. The adaptive command reads the reference journal and prints the comparison in its JSON result.

```sh
./bin/serial_transfer clear-obstacle dynamic --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --fidelity dynamic --remove-receiver-during-standby --handoff-trace dynamic.jsonl --verify-reset > dynamic.json
./bin/serial_transfer clear-obstacle adaptive --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --fidelity adaptive --remove-receiver-during-standby --handoff-reference dynamic.jsonl --handoff-trace adaptive.jsonl --verify-reset > adaptive.json
./bin/gz-sim-rs adaptive --server --replay --web-viewer 9002
```

Use 0.1 kg for the other payload, or omit `--remove-receiver-during-standby` from both commands to keep the shelf. The release comparison runs each case with one and four Bevy threads. From a source checkout, the equivalent executable is built with `RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example serial_transfer`.

Open gz-web-rs and play or scrub to 31.282 s. The portable archive includes both modes for the 200 g removal, the 200 g retained-shelf control, and the 100 g removal. [Viewer setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) · [Open local playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Download the recordings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.4/light-arm-wake-replays.tar.zst) · [View the comparison](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.4/light-arm-wake.jpg)

The measurements asset records command counts and digests, first resumed impulses and velocities, and maximum trajectory error for all four pairs. The timing asset reports five alternating-order 200 g removal pairs on one pinned core. Each timed run uses one Bevy thread, writes a native replay, and omits detailed trace and reset verification. Standby percentiles cover the 250 public solves between parking and removal. [Measurements](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.4/light-arm-wake.json) · [Step timings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.4/light-arm-wake-cost.json)
