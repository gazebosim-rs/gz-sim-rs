<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Push recovery while stepping onto a 5 mm deck

During its first swing, the 75 kg humanoid recovered from an 80 ms, −120 N lateral push at every tested solver step. A −500 N push brought it down at all three resolutions. At −60 N the ordinary 1 ms simulation fell on the deck and recovered on level ground. Reducing the native step to 0.5 or 0.25 ms changed that deck outcome to recovery. The tested forces do not establish a single strength threshold. [Watch the runs in gz-web-rs](humanoid-terrain-view.md)

## Test conditions

On each course the robot attempted four alternating footsteps over 30 s. A constant signed force acted in world Y at the chest center of mass from 3.380 to 3.460 s while the right foot was airborne. Negative force points toward the swing foot. Each pushed run matched its own unforced physical trace through 3.380 s and first diverged at 3.381 s. At the same 1 ms step, ordinary ownership and explicit continuous Dynamic ownership reproduced every observation byte for byte for all 18 terrain and force combinations. The finer runs used the same 1 ms controller clock and held its inputs through two or four native solves. Public reactions sum the native impulses on each body across that millisecond. The foothold controller used the same 1 N load threshold per contact at every native resolution.

Each entry is the outcome on that terrain and solver step. **Walked** requires four measured landings, both rear soles beyond the edge and 500 ms of stable bilateral support without a fall. A number is the time in seconds of the first measured fall. The 0.25 ms column covers five 5 mm deck trials. The full campaign contains 59 physical runs across 18 input combinations, including the two ownership modes. [Course, fall and landing criteria](humanoid-terrain.md)

| Chest push | Applied impulse | Level 1 ms | Level 0.5 ms | Deck 1 ms | Deck 0.5 ms | Deck 0.25 ms |
|---:|---:|---:|---:|---:|---:|---:|
| −500 N | −40.0 N·s | 5.364 s | 5.409 s | 4.776 s | 4.780 s | 4.776 s |
| −350 N | −28.0 N·s | Walked | Walked | Walked | Walked | — |
| −260 N | −20.8 N·s | Walked | Walked | Walked | 12.193 s | — |
| −120 N | −9.6 N·s | Walked | Walked | Walked | Walked | Walked |
| −60 N | −4.8 N·s | Walked | Walked | 7.686 s | Walked | Walked |
| −30 N | −2.4 N·s | Walked | Walked | Walked | Walked | Walked |
| 0 N | 0 N·s | Walked | Walked | Walked | Walked | Walked |
| +60 N | +4.8 N·s | Walked | Walked | Walked | Walked | — |
| +120 N | +9.6 N·s | Walked | Walked | Walked | Walked | — |

## First right-foot touchdown on the deck

The first impulse is the total upward reaction on the right foot over the first public millisecond carrying more than 1 N. The 10 ms total starts with each run’s own touchdown. For the −120 N push the first-sample impulse varied sevenfold, while the 10 ms total varied by 4.5% between the 1 and 0.25 ms runs. All three crossed with zero measured joint-limit overshoot. At −60 N, the 1 and 0.5 ms center-of-mass paths stayed within 5.29 mm during the first half-second after the push. They later separated by up to 1.52 m as the ordinary run fell.

| Push | Native step | First load | First impulse | First 10 ms | First subsequent 50 ms of two-foot contact begins |
|---:|---:|---:|---:|---:|---:|
| −120 N | 1 ms | 3.465 s | 0.508 N·s | 15.078 N·s | 3.615 s |
| −120 N | 0.5 ms | 3.466 s | 3.719 N·s | 15.688 N·s | 3.647 s |
| −120 N | 0.25 ms | 3.465 s | 3.453 N·s | 15.762 N·s | 3.640 s |
| −60 N | 1 ms | 3.572 s | 0.098 N·s | 1.189 N·s | 3.682 s |
| −60 N | 0.5 ms | 3.583 s | 0.109 N·s | 0.779 N·s | 3.691 s |
| −60 N | 0.25 ms | 3.582 s | 0.131 N·s | 1.080 N·s | 3.743 s |

For the −120 N push, the left/right root-mean-square public impulse differences between the 1 and 0.5 ms runs were 0.128/0.118 N·s from push onset to 30 s. The load-weighted sole slip paths over that period were 216/347 mm at 1 ms, 170/42 mm at 0.5 ms and 94/18 mm at 0.25 ms. These paths accumulate local material motion at the load-bearing contact witnesses. The largest stance-foot center drifts during a qualifying swing were 0.84, 0.95 and 1.01 mm respectively. The terminal mean total vertical reactions were 735.76, 735.77 and 735.63 N against a robot weight of 735.75 N.

Every resolution integrated from the same authored start. By push onset its center of mass on the deck differed from the 1 ms run by 0.343 mm at 0.5 ms and 1.536 mm at 0.25 ms. This comparison measures closed-loop sensitivity, including changes in pre-push state. A useful follow-up is to restart these impacts from a common pre-contact state and vary only the native step through touchdown. The machine-readable records include each landing, fall time, joint-limit excursion, per-foot reaction differences and loaded slip paths for all tested cases. [Full results](humanoid-push-envelope.json)

## Reproduce a matched trial

Run from the repository root with a fresh output directory. Each simulation writes a 1 ms physical trace, a result summary, the world and a gz-web-rs recording.

```sh
RUSTC_WRAPPER= cargo build --locked --release --no-default-features -p gz-sim-cli --example humanoid_terrain
terrain=target/release/examples/humanoid_terrain
mkdir -p target/push-audit
trial=target/push-audit
"$terrain" "$trial/quiet" --height-mm 5 --push-n=0
"$terrain" "$trial/ordinary" --height-mm 5 --push-n=-120
"$terrain" "$trial/fine" --height-mm 5 --push-n=-120 --continuous --reference-substeps 2
"$terrain" "$trial/fine-quiet" --height-mm 5 --push-n=0 --continuous --reference-substeps 2
RUSTC_WRAPPER= cargo run --locked --release --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin humanoid_push_check -- "$trial/quiet" "$trial/ordinary" "$trial/fine" "$trial/fine-quiet"
```

For the full suite, name the output directories `{level,uneven}-{n500,n350,n260,n120,n60,n30,n0,p60,p120}-{candidate,continuous,fine}` according to the table. Use `--height-mm 0` for level and `5` for uneven. Use ordinary ownership for candidate, `--continuous` for continuous and add `--reference-substeps 2` for fine. For the five deck cases in the last column add a `quarter` directory generated with `--continuous --reference-substeps 4`. Pass `--suite SWEEP_DIR` to the same Rust checker to reproduce the full JSON.
