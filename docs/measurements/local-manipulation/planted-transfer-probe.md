<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Keeping weight on a foot after it touches down

Both previously intermittent landings took sustained weight within 60 ms. On course 4093 the right foot stayed loaded from the first touch to the end of the step. Course 5927 still had a one-millisecond interruption, then the right foot stayed loaded for the rest of the step.

![Actual gz-web-rs views and measured loads on the moving foot after matched touchdowns](planted-transfer-probe.jpg)

## What changed at touchdown

In the [softer walking trials](soft-touchdown-validation.md), step 5 of course 5927 had the largest fresh-course reload pulse. Step 3 of course 4093 had the longest unloaded gap in the repeat set. Both are right-foot landings. We selected them before tuning the transfer controller.

Each branch starts by loading the same softened world and walking to the selected step. Every millisecond from the beginning of that step through first contact, the probe compares all 31 links’ poses and velocities, all 30 joint states and commands, and both feet’s impulses. The second branch enables planted transfer immediately after the first measured load. The robot receives the first new command on the following millisecond. Every command is checked against the preceding ground reaction. The intervention ends with this step. Both branches share the same touchdown clock, foot position, incoming speed and first impulse.

A loaded millisecond has more than 0.001 N·s of upward normal impulse on the foot. Sustained transfer starts at the first of 30 consecutive milliseconds holding at least 10% of the 75 kg robot’s weight (73.575 N). A lower force can keep contact without meeting that condition. The table counts every loss and return through the first 400 ms, including events after sustained transfer begins. Worst reload integrates the full 20 ms starting at recontact, even if the last few samples extend beyond the 400 ms window.

| Course / step | Gait | First contact held (ms) | Unloaded (ms) | Longest gap (ms) | Reload times after first contact (ms) | Worst reload (N·s) | Sustained start (ms) |
| --- | --- | ---: | ---: | ---: | --- | ---: | ---: |
| 5927 / 5 | Softened | 1 | 7 | 7 | 8 | 3.081 | None |
| 5927 / 5 | Planted | 1 | 1 | 1 | 2 | 2.323 | +57 |
| 4093 / 3 | Softened | 1 | 395 | 354 | 8, 21, 34, 45 | 0.983 | None |
| 4093 / 3 | Planted | 400 | 0 | 0 | None | — | +43 |

## Loads on both feet

Each window includes the first touch. Rolling peaks are the heaviest consecutive samples contained entirely in those 400 milliseconds. All values below are upward ground impulses in N·s.

| Course | Gait | Right, first 1 / 20 / 100 ms | Right, rolling 1 / 20 / 100 ms peaks | Right, first 400 ms | Left, first 400 ms |
| --- | --- | ---: | ---: | ---: | ---: |
| 5927 | Softened | 0.913 / 3.571 / 7.352 | 0.913 / 3.571 / 7.352 | 25.70 | 271.79 |
| 5927 | Planted | 0.913 / 3.205 / 9.510 | 0.913 / 3.205 / 12.885 | 38.43 | 259.10 |
| 4093 | Softened | 0.481 / 1.002 / 2.126 | 0.562 / 1.002 / 2.126 | 2.13 | 294.86 |
| 4093 | Planted | 0.481 / 2.715 / 13.128 | 0.512 / 4.004 / 18.716 | 60.73 | 234.14 |

## Movement during transfer

Drift is measured at each foot’s link origin relative to its position at the end of the first loaded millisecond. Rotation and motion while unloaded both move that origin. The loaded-only forward drift column excludes ticks when the foot carried at most 1 N.

| Course | Gait | Right, final X / Y / Z change (mm) | Right, largest absolute X change while loaded (mm) | Left, largest 3D displacement (mm) |
| --- | --- | ---: | ---: | ---: |
| 5927 | Softened | -0.99 / +6.39 / +3.17 | 0.99 | 0.04 |
| 5927 | Planted | -0.30 / +3.88 / +2.56 | 1.20 | 0.05 |
| 4093 | Softened | -8.47 / -34.37 / +12.66 | 0.13 | 0.26 |
| 4093 | Planted | -0.98 / +2.25 / +4.12 | 0.98 | 0.17 |

On 4093 the largest displacement of the right foot dropped from 37.60 to 4.80 mm. Its 20 ms peak rose from 1.00 to 4.00 N·s as it began to bear weight. The loaded-only X measurements include five samples in the softened run and all 400 in the planted run. On 5927 the largest displacement dropped from 7.20 to 4.66 mm and the 20 ms peak fell from 3.57 to 3.20 N·s. In both cases the left foot remained loaded for all 400 ms. Some of the weight it previously carried shifted to the right foot.

## After 400 ms

The controller increases the landing leg’s minimum share of inverse-dynamics support effort to 22%, extends its reach by up to 1.25 mm and applies bounded horizontal feedback. These motor references taper from 500 to 750 ms. The solver determines the actual ground reactions. Both cases had 749 consecutive command samples. The first new command and native change occurred at 14.049 s and 8.028 s respectively.

The probe reports the rest of the current step separately, starting 400 ms after first contact. This covers 552 more ticks for 5927 and 573 for 4093. On 5927 both gaits held contact for that entire remainder. On 4093 the softened gait unloaded for 269 more ticks, while the planted gait stayed loaded. The right foot’s heaviest 20 ms in those later intervals was 14.44 → 14.42 N·s on 5927 and 15.06 → 13.90 N·s on 4093. Those higher values occur as the robot puts more of its body weight on the new support.

## Run the matched steps in gz-web-rs

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example soft_touchdown_probe -- \
  planted-probe --planted-transfer
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  planted-probe/seed-4093-step-3/planted/replay --server --replay --web-viewer 9002
```

Use a new output directory. Open [the gz-web-rs viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) and press Play. Inspect 8.027–8.426 s for course 4093 or 14.048–14.447 s for course 5927. Serve `softened/replay` to inspect the corresponding baseline. The two SDF files are identical because the probe applies its one-step override in Rust. The probe also writes the per-millisecond native `trace.jsonl`, the chosen step’s 5 ms replay and both arms’ `comparison.json`. Omitting `--planted-transfer` runs the earlier [soft touchdown experiment](soft-touchdown-probe.md).

## Verification

The two softened baselines reproduced both feet’s loads, forward positions and vertical velocities on all 6,000 recorded ticks of the selected steps. An independent check also confirmed the first changed tick and all 749 commands per case. The earlier default probe produced byte-identical output. Four matched and six synchronized replays passed WebGPU playback and reset in gz-web-rs. The paired walks’ 2,411 load-share readings and 192 impulse totals were checked against the recorded per-deck impulses. [Whole-walk results and replay instructions](planted-transfer.md)

The native experiments, 11 short tests and seven interrupted or conflicting output runs exercised 736 of 759 LLVM regions (96.97%), 405 of 410 lines (98.78%) and all 43 functions in the three production probe files. Including the shared writer and transfer metrics gives 97.22% of regions and 99.02% of lines. Both measurements exclude test sources. Run the short tests with `cargo test --release --locked -p gz-sim-cli --example soft_touchdown_probe`.
