# Refining a missed catch over two finite supports

The parcel missed the moving jaws and hit a narrow stand before settling on the lower tray. Refining the native clock around the stand and tray reduced the final position error from **50.24 mm to 2.20 mm** against the original continuous 1 µs run. The two finest full-course references tipped to the opposite side. This release qualifies the original comparison and measures the sensitivity of the tumble. [Measurements and native work](missed-landing.json) · [Matched first-impact study](missed-impact.md)

| Phase | Runnable change and measured result |
|---:|---|
| 109 | Resolve each collision box and its center of mass from SDF, including collision translations and rotations. A reusable scene helper computes finite world bounds from the committed link pose, COM velocity, angular velocity and authored gravity. The two supports in the fixture are static. |
| 110 | When the moving-jaw guard declares a miss, nominate the next tick if the swept parcel bounds overlap either support, including a 0.5 mm contact margin. Nominated ticks refine the native world holding this robot, parcel and supports. The decision and actuator clocks stay at 200 µs. |
| 111 | Return to an ordinary tick in separated flight. On the tray, require 10 continuous ms with more than 0.1 N of support, COM speed under 2 mm/s and spin under 0.1 rad/s before demoting. A loss of support or renewed motion rearms the test. The 1 µs policy selected 1,347 public ticks. |
| 112 | Compare 1, 8, 25, 50, 100, 200 and 400 native calls near the supports against continuous 1 µs. Final discrepancies were 50.24, 27.19, 64.74, 3.63, 5.56, 2.20 and 10.21 mm. At 200 calls the peak full-path discrepancy fell from 53.35 to 21.23 mm. The trend over the entire tumble is nonmonotonic. |
| 113 | Rerun from the authored initial state with continuous 2, 1, 0.5 and 0.25 µs steps. At the two finest settings both references settled on the negative-Y side, 15.69 mm apart. Selective 0.25 µs also settled there, 17.50 and 13.36 mm from those two references. |
| 114 | Retest the rising, early, falling, delayed and heavy catches. The loss-of-reach guard never activated the landing policy. Each adaptive and continuous trace, manifest and frame stream reproduced its previously shipped counterpart byte for byte. |
| 115 | Record the actual native calls, timing and absolute errors at each resolution, including failed outcomes. The nominal 1 µs policy needed 275,253 native calls for the 1.44 s task, versus 1,440,000 for continuous 1 µs. |

## What the extra reference changed

Each column below is a continuous, independently simulated gripper and parcel starting from the original authored state. Each selective row starts with the ordinary adaptive gripper clock and turns on a faster native grid for imminent support contact after a miss. This includes sensitivity during the original grasp and free fall. The matched-state study separately holds the entire incoming command and state history fixed to isolate the first impact.

| Native stepping | Final error vs continuous 1 µs | vs continuous 0.5 µs | vs continuous 0.25 µs |
|---|---:|---:|---:|
| Original adaptive | 50.24 mm | 33.12 mm | 38.70 mm |
| Selective 1 µs | 2.20 mm | 78.88 mm | 75.59 mm |
| Selective 0.5 µs | 10.21 mm | 77.05 mm | 75.58 mm |
| Selective 0.25 µs | 61.64 mm | 17.50 mm | 13.36 mm |

In particular, the continuously fine 1 µs and 0.5 µs runs finish **77.20 mm apart**. The 1 µs policy passes the course limit of 10 mm endpoint error and 30 mm peak path error against the original 1 µs reference. At 0.25 µs the endpoint alone exceeds that limit. All landings and failures are preserved in the measurements. The final resting location remains unresolved.

Across three one-core release runs, the median sum of Bevy step times was **3.450 s selective and 23.543 s continuous** at 1 µs. Median public-step p95 was **2.572 ms and 4.202 ms**, respectively. The recordings, controller calculations and next-step nomination run outside this timer. Both physics policies ran with the same external clock, thread count and authored inputs. Each repeat reproduced the selective physical trace byte for byte.

## Run the comparison

Run from a clean directory using a new output name. The second trial saves the complete trajectory and returns a nonzero status when its stricter endpoint check fails.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example moving_grip_catch -- miss target/landed --refine-landing
target/release/examples/moving_grip_catch miss target/finer-landing --refine-landing --landing-steps 800 --reference-steps 800
target/release/gz-sim-rs --server --replay --web-viewer 11608 target/landed/adaptive/landing-replay
```

Each output has the original course traces and recordings, native parcel poses, a denser replay around the stand impact, actual step costs and the checked error limits. For the five catches use `rising`, `early`, `falling`, `delayed` or `heavy` in place of `miss`. [Visual guide and portable recordings](missed-catch-view.md) · [Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11608%2F)
