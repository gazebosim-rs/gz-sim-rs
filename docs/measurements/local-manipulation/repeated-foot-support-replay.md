<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Watch the right foot take weight after a bounce

![Native gz-web-rs pose at support onset, both measured force histories and the next landing](repeated-foot-support-1821719.jpg)

On course 1821719 the seventh step first touches at 19.911 s and unloads
one millisecond later. At 20.002 s the revised right foot begins carrying
10% of standing weight continuously. The 1.4.0 foot does so at 20.007 s.
The green flag marks the first 30 consecutive samples carrying that load,
and the smaller colored dot shows the landing foot's current force.
The native replay includes both complete holds.
[Open the matched landing in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12042%2F)
· [Measurements across courses](repeated-foot-support.md)

## Compare the three landings

On course 1821719 the right foot loaded sooner. On courses 3359084 and
23003 the revised walker reproduced the 1.4.0 force and motion records.
Both walkers took weight at 20.010 s on the second right-foot course and
23.000 s on the left-foot course. The complete 26-second walks on those
two courses also matched frame for frame.

| Course and landing | Sustained load, 1.4.0 → revised | Loaded slide, 1.4.0 → revised | gz-web-rs |
| --- | ---: | ---: | --- |
| 1821719 step 7, right foot | 96 → 91 ms | 11.042 → 10.122 mm | [Matched landing](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12042%2F) |
| 3359084 step 7, right foot | 112 → 112 ms | 9.303 → 9.303 mm | [Matched landing](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12056%2F) |
| 23003 step 8, left foot | 87 → 87 ms | 25.358 → 25.358 mm | [Matched landing](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12057%2F) |

![Both right-foot force traces coincide on course 3359084](repeated-foot-support-3359084.jpg)

![Both left-foot force traces coincide on course 23003](repeated-foot-support-23003.jpg)

Course 23003 ends with a left-foot landing at 22.913 s. Its full-walk
recording samples every 50 ms. Use the matched landing above to see
the individual milliseconds and the complete 30 ms hold.
[Watch the revised full walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12058%2F) · [Watch the 1.4.0 full walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12053%2F)

## Play the recorded comparisons

From the simulator checkout, extract the three replays into a fresh directory.
Use the installed 1.4.0 server and the separate gz-web-rs frontend on port
8082. The orange walker shows 1.4.0 and the teal walker shows the revised
response. [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
src=$(pwd -P)
gz=/path/to/gz-sim-1.4.0
mkdir repeated-replay && cd repeated-replay
tar -xJf "$src/docs/measurements/local-manipulation/repeated-foot-support-replay.tar.xz"
"$gz/bin/gz-sim-rs" repeated-foot-support --server --replay --web-viewer 12042
```

For course 3359084, use the archive directory `repeated-foot-support-3359084`
and port 12056. For the left-foot landing on course 23003, use
`repeated-foot-support-23003` and port 12057.

## Regenerate the matched replay

Run the following in the simulator checkout with fresh output directories.
The public 1.4.0 walking command accepts all three terrain seeds. Its matched
probe only offers courses 1061 and 1559. To capture the earlier simulator's
millisecond poses and contact cache, build the tagged release with this
checkout's additional probe fixtures. The patch changes the probe's course
selection and recording window.

```sh
src=$(pwd -P)
mkdir repeated-landing && cd repeated-landing
out=$(pwd -P)
git -C "$src" worktree add --detach "$out/probe-1.4.0" v1.4.0
git -C "$src" diff v1.4.0 -- crates/gz-sim-cli/examples/soft_touchdown_probe.rs \
  crates/gz-sim-cli/examples/soft_touchdown_probe/peak.rs | git -C "$out/probe-1.4.0" apply -
export RUSTC_WRAPPER=
seed=1821719
cargo run --locked --release --manifest-path probe-1.4.0/Cargo.toml -p gz-sim-cli \
  --example soft_touchdown_probe -- "previous-$seed" --return-peak="$seed" --ground-reactions
cargo run --locked --release --manifest-path "$src/Cargo.toml" -p gz-sim-cli \
  --example soft_touchdown_probe -- "revised-$seed" --return-peak="$seed" --ground-reactions \
  --reference "previous-$seed/result.json"
cargo run --locked --release --manifest-path "$src/Cargo.toml" -p gz-sim-cli \
  --example terrain_walk -- "comparison-$seed" --compare-return-peak "previous-$seed" "revised-$seed" --show-support
cargo run --locked --release --manifest-path "$src/Cargo.toml" -p gz-sim-cli \
  --bin gz-sim-rs -- "comparison-$seed" --server --replay --web-viewer 12042
```

Set `seed` to 3359084 or 23003 to regenerate the other pairs. On each
course the public 1.4.0 walking binary reproduced all 3,000 recorded
millisecond load and motion samples. In the order shown in the table,
the three checks covered 5,718, 6,437 and 6,355 native contact vectors
and every rendered pose shared by the two sampling schedules. Each
matched probe also checked the cached contact impulses through support loss.

The selected controller reproduced all 534 paired frames in the
gz-web-rs close-ups, including their load gauges and lifecycle catalogs.
The replay bundle SHA-256 is
`71260abefff9f74c15d3793ab09cc9b8c22094a6f8c7bbb61a0d03b33c216bf8`.

## Watch the unchanged course

Course 19001 was reserved before the final comparison. From the output
directory used above, run the public 1.4.0 walker and the revised walker.
Serve each lane in its own terminal. The entire walk lasts 26 seconds
and each recording contains 521 frames. All 521 frames matched byte for
byte between the two walkers. [Watch the 1.4.0 walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12044%2F)
· [Watch the revised walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12043%2F)

```sh
gz=/path/to/gz-sim-1.4.0
"$gz/bin/terrain_walk" old-steps --unseen-seed 19001 --cushion-recontact
cargo run --locked --release --manifest-path "$src/Cargo.toml" -p gz-sim-cli \
  --example terrain_walk -- new-steps --unseen-seed 19001 --cushion-recontact
"$gz/bin/gz-sim-rs" old-steps/seed-19001/cushioned/replay --server --replay --web-viewer 12044
```

```sh
/path/to/gz-sim-1.4.0/bin/gz-sim-rs new-steps/seed-19001/cushioned/replay --server --replay --web-viewer 12043
```

Use seed 23003 in the same two full-walk commands to regenerate the left-foot course. Use ports 12053 (1.4.0) and 12058 (revised) to open their viewers.
