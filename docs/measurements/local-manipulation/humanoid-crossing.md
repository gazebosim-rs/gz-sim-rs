# At what platform height does the humanoid fall?

The pressure-guided robot cleared a 5.75 mm rise and fell at 6 mm. The original policy cleared 5 mm and fell at 5.25 mm. **There is no single reliable height limit yet.** The continuous runs still changed outcome as the contact step got shorter. At 10 mm, the robot fell with four and eight solves per millisecond but crossed with sixteen.

Each number below is the time of the first fall in seconds. A check mark means the robot finished the crossing and stood steadily for at least the last half second. The three rightmost columns give the number of continuous contact solves per millisecond.

| Rise (mm) | Original | Pressure-guided | 4 | 8 | 16 |
|---:|---:|---:|---:|---:|---:|
| 5 | ✓ | ✓ | ✓ | ✓ | ✓ |
| 5.25 | 6.879 | ✓ | 26.817 | ✓ | ✓ |
| 5.5 | 6.770 | ✓ | ✓ | ✓ | ✓ |
| 5.75 | 6.405 | ✓ | ✓ | ✓ | ✓ |
| 6 | 6.631 | 26.585 | 6.547 | ✓ | ✓ |
| 7 | 5.853 | 5.939 | 5.880 | ✓ | ✓ |
| 8 | 5.573 | 5.627 | 5.617 | 6.340 | ✓ |
| 9 | 5.477 | 5.525 | 5.486 | 5.756 | ✓ |
| 10 | 5.373 | 5.407 | 5.381 | 5.648 | ✓ |

The pressure-guided policy matched the four-step reference at 8 of 9 heights, the eight-step reference at 7 and the sixteen-step reference at 4. The original policy matched at 7, 4 and 1 heights respectively. All three references agreed only at 5, 5.5 and 5.75 mm. Pressure guidance matched all three of those crossings. The original matched only the lowest one. Sixteen solves per millisecond is the finest comparison tested here. It still needs a convergence check.

Two late falls matter for interpreting the table. At 5.25 mm the four-step run made all four placements and then fell, even though it succeeded at the next two heights. At 6 mm pressure guidance delayed the fall by 19.954 s compared with the original policy. The fourth foot landed at 25.700 s and the robot fell 885 ms later. Scoring on placement alone would miss both failures.

## How to read the measurements

Each trial lasts 30 seconds. An 80 ms, 60 N sideways push starts at 3.380 s, with the right foot in the air. A successful crossing requires four placements, both heels beyond the platform edge, a stable final stand and no recorded fall. The first fall is recorded when the pelvis drops below 0.62 m, the torso tilts more than 0.6 radians or another link takes more than 0.001 N·s of support impulse. This check runs every millisecond. A late fall counts even if all four foot placements have already occurred.

The original and pressure-guided policies can take four native contact steps during a threatened transfer. The continuous runs take four, eight or sixteen contact steps every millisecond. All use the same 1 ms controller interval. The audit checks the authored worlds, clock, contact-point loads, measured outcomes and the common observations before the adaptive schedules separate. It reports every change of outcome between adjacent sampled heights. A reported interval only brackets the tested points. The three continuous resolutions also test how sensitive that bracket is to the choice of time step.

## Run all 45 trials

From the extracted Linux release, choose a new output directory with about 25 GiB free. The terrain example accepts decimal millimeters with up to three digits after the decimal point. Each run retains the world, 1 ms observations, contact-point journal, outcome and native replay.

```bash
set -e
mkdir crossing
for h in 5 5.25 5.5 5.75 6 7 8 9 10; do
  walk=(./bin/humanoid_terrain --height-mm "$h" --continuous --push-n=-60 --foot-pressure)
  "${walk[@]}" --reference-substeps 4 --auto-transfer "crossing/$h-baseline"
  "${walk[@]}" --reference-substeps 4 --pressure-transfer "crossing/$h-pressure"
  "${walk[@]}" --reference-substeps 4 "crossing/$h-fine"
  "${walk[@]}" --reference-substeps 8 "crossing/$h-finer"
  "${walk[@]}" --reference-substeps 16 "crossing/$h-finest"
done
./bin/humanoid_foot_pressure --sweep crossing > crossing.json
```

To run from a source checkout, build the example with `RUSTC_WRAPPER= cargo build --locked --release --no-default-features -p gz-sim-cli --example humanoid_terrain` and the audit with `RUSTC_WRAPPER= cargo build --locked --release --manifest-path tools/physics-audit/numerics/Cargo.toml --bin humanoid_foot_pressure`. Use `target/release/examples/humanoid_terrain` and `tools/physics-audit/numerics/target/release/humanoid_foot_pressure` in the commands above.

## Watch the difference

To inspect the 6 mm pressure-guided trial, start the replay server and open gz-web-rs. The orange marker follows the right foot’s measured load center. The cyan marker follows the left. The original policy uses `6-baseline/replay`, and the 16-step reference uses `6-finest/replay`.

```sh
./bin/gz-sim-rs crossing/6-pressure/replay --server --replay --web-viewer 9002
```

[Open local playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) · [View the comparison](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.7/crossing-sweep.jpg) · [Download selected recordings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.7/crossing-sweep-replays.tar.zst) · [Download the measurements](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.7/crossing-sweep.json)
