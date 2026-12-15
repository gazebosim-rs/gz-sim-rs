<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# A foot that touches, unloads, then lands again

The probe isolates two left-foot landings from the previous [planted walking trials](planted-transfer.md). On course 1373 the sixth swing grazed the ground at 16.928 s. On the moving-tread course the eighth swing did so at 22.908 s. Both feet were loaded at those instants. In both cases the arriving foot lost load on the following millisecond while the right foot continued to support the robot.

![Matched native gz-web-rs views and both feet’s measured normal reactions](return-impact-probe.jpg)

## Repeat the experiment

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example soft_touchdown_probe -- \
  return-probe --return-impact
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  return-probe/seed-1373-step-6/cushioned/replay --server --replay --web-viewer 9002
```

Use a fresh output directory. [Start gz-web-rs](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend), then [open the replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) and press Play. Serve the sibling `planted/replay` for the baseline. The second pair is in `lower-step-8/{planted,cushioned}/replay`. These replays store native poses every 5 ms during the selected step and every 50 ms during the preceding walk. The two older probe modes remain available by omitting the flag or passing `--planted-transfer`.

On the local demo host the two matched replays for course 1373 are [planted](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12014%2F) and [cushioned](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12015%2F). Inspect 16.928–17.100 s. For the lower tread use the [planted](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12016%2F) and [cushioned](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12017%2F) replays at 22.908–23.100 s.

## What the comparison measures

Each branch loads the same SDF and simulates the whole preceding walk. On the moving course both branches lower the same tread by 3 mm after the first 1.200 s of the walk. Every millisecond from the start of the chosen step through the first unloaded interval, the probe compares native measurements and a digest of all 31 links’ poses and velocities and all 30 joint states and commands. The probe then enables the return controller for the candidate’s current step. The baseline keeps the original planted controller. An unloaded foot has at most 0.001 N·s upward normal impulse in that millisecond. A gap can be brief even while the foot remains geometrically close to the tread.

Each branch’s `trace.jsonl` records the individual foot positions, velocities, both ground reactions, center-of-mass motion, controller commands and loaded support witnesses every millisecond. A witness is the closest geometric point on a named support at the end of that tick. A pair’s measured impulse includes every native contact substep. Its location in the report describes the geometry around that load and does not identify a center of pressure.

`comparison.json` identifies every loss and return in the first second, both feet’s accumulated upward impulses, rolling 1, 20 and 100 ms peaks, the largest 3D displacement of each foot origin, and loaded sliding distance. Each return includes the following 20 consecutive samples even if the event occurs near the end of that second. A full-window peak must fit inside the second. Timestamps in the JSON are absolute milliseconds since the start of the walk. All left/right sums in a peak use the **same interval**.

The reported normal impulses omit friction. The separately inferred upward support is the change in vertical momentum plus the magnitude of gravity’s downward impulse. The two peaks can occur on different ticks. A nonzero difference can include vertical friction at tread edges and numerical error. Sliding distance integrates the tangential speed of the loaded witnesses, weighted by each deck’s share of the upward reaction. Foot-origin drift also includes rotation and time spent unloaded.

## Matched results

Both selected swings arrive on the left foot. Times in the tables below are measured from each branch’s identical first contact. Each return pulse begins at that branch’s own first return. The two return times can differ. Sustained support begins with 30 consecutive 1 ms loads on the left foot at or above 10% of standing weight.

| Course / step | Gait | Return time (ms) | First return, both feet over 20 ms (N·s) | Heaviest 20 ms anywhere in 1 s (N·s) | Heaviest 1 ms (N·s) | Sustained start (ms) |
|---|---|---:|---:|---:|---:|---:|
| seed-1373 / 6 | planted | 31 | 19.203 | 20.377 | 2.939 | 44 |
| seed-1373 / 6 | cushioned | 10 | 13.778 | 18.296 | 3.964 | 58 |
| lower / 8 | planted | 42 | 21.288 | 21.307 | 3.671 | 42 |
| lower / 8 | cushioned | 16 | 18.602 | 20.208 | 3.797 | 60 |

| Case | Gait | First-second gaps on left (ms) | Left / right time unloaded (ms) | Left / right loaded slip (mm) | Left / right maximum foot-origin drift (mm) |
|---|---|---|---:|---:|---:|
| seed-1373 | planted | 30 | 30 / 0 | 45.56 / 2.34 | 49.20 / 3.17 |
| seed-1373 | cushioned | 9, 10, 7, 2 | 28 / 0 | 22.42 / 2.46 | 22.96 / 2.55 |
| lower | planted | 41, 189 | 230 / 0 | 11.61 / 0.06 | 54.45 / 4.13 |
| lower | cushioned | 15, 1, 3, 2, 1, 1, 42 | 65 / 0 | 31.03 / 0.13 | 42.45 / 3.22 |

### Where was the largest reaction?

For the largest combined 20 ms pulse, the table gives the start offset and both feet’s contributions over exactly those samples. The coordinates are world X/Y/Z in metres at the start of the interval, using the landing foot’s closest point on the support with the largest upward impulse that tick.

| Case | Gait | Pulse start (ms) | Left / right in pulse (N·s) | Landing support / world point (m) | Motion-inferred 20 ms maximum (N·s) | Full-second normal minus inferred impulse (N·s) |
|---|---|---:|---:|---|---:|---:|
| seed-1373 | planted | 38 | 9.402 / 10.975 | Deck 3 / (0.7196, 0.0396, 0.0000) | 20.369 | -45.378 |
| seed-1373 | cushioned | 17 | 5.216 / 13.079 | Deck 3 / (0.7220, 0.0401, 0.0000) | 18.299 | -35.279 |
| lower | planted | 43 | 10.772 / 10.535 | Deck 3 / (0.9088, 0.0598, 0.0000) | 21.292 | +1.372 |
| lower | cushioned | 22 | 9.414 / 10.794 | Deck 3 / (0.9134, 0.0608, 0.0000) | 20.182 | +0.075 |

Both cases passed the three predeclared checks. The first return and the heaviest 20 ms in the first second each delivered less combined normal impulse, and the left foot took sustained weight within 400 ms. Shorter events did not improve across the board. In both cases the largest single millisecond carried more impulse, and sustained loading began later. The lowered tread produced more brief interruptions and more sliding under load even though the foot spent 165 ms less time unloaded.

[Compare complete walks on new courses and moving treads](return-impact.md)

## Verification

Independent checks reproduced the historical baseline’s two foot loads, both foot X positions and vertical velocities, and the robot’s vertical center-of-mass motion at all 6,000 recorded ticks. Both experimental branches matched through 16.929 s and 22.909 s respectively. In each case the first altered native state and first command were one millisecond later, and 149 consecutive command samples followed. Comparing the raw traces also reproduced the force peaks, momentum peaks, return clocks and left/right sliding integrals.

All four matched replays passed actual WebGPU playback, checked the recorded shapes and poses on every frame, and reset to zero in gz-web-rs. To run the 18 short probe tests, use `cargo test --release --locked -p gz-sim-cli --example soft_touchdown_probe`. Running the three native probe modes and interrupted-output cases as well exercised 1,224 of 1,266 LLVM regions (96.68%) and 661 of 667 lines (99.10%) in the four production probe files. Including the shared scene and recording helpers and transfer measurements gives 96.16% of regions and 98.91% of lines. Test source is excluded from those counts. Both previous probe modes reproduced their historical outputs byte for byte.

Six complete paired walks also passed WebGPU playback and reset, including all three unseen courses and the raised, lowered and unchanged tread. Their 20 ms averages and running peaks were checked against the full-rate per-deck impulses on each branch, including values that peaked between the 50 ms display frames. [See all six walking comparisons](return-impact-courses.jpg). On the local demo host, [watch the paired walk on unseen course 1559](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12018%2F) near 22.950 s. The taller peak indicator at that instant shows the largest load **so far**; the original gait reaches its larger peak later in the same step.
