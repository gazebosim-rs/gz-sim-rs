<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Taking weight after the right foot grazes a tread

On course 1061 the right foot touches down at 19.906 s, then loses support
one millisecond later. The previous cushion kept pushing it toward the tread
as the foot accelerated downward. The revised controller stops that downward
search if the additional approach over its 150 ms response horizon exceeds
one 1.25 mm planting stroke at the current engagement. The joint motors still
use their normal 1 ms clock, and the native solver computes the resulting
motion, ground reactions and friction. The cushion is opt-in.

| Measured over the second following touchdown | Previous cushion | Revised cushion |
| --- | ---: | ---: |
| Largest upward normal impulse in 1 ms, both feet | 4.943 N·s | 2.819 N·s |
| Largest upward normal impulse in 20 ms, both feet | 22.239 N·s | 19.330 N·s |
| Loaded sliding at the landing foot | 21.047 mm | 20.980 mm |
| Start of sustained weight on the landing foot | 54 ms | 107 ms |

Sustained weight means at least 10% of standing weight for 30 consecutive
milliseconds. The slip measurement integrates loaded contact-point speed
over the entire first second. At 19.916 s the controller first withheld
2.87 mm of downward motion from its motor target. The descending foot had
accelerated from 0.124 to 0.135 m/s. Reducing the peak came with a 53 ms
delay in sustained support.

The two probes matched 19,908 native samples of body state, motor commands
and contact measurements through the first loss of support. They also
matched all 12 cached contact points at that instant. Both runs continue
forward from their respective simulation states. [Earlier sharp landing
on the left foot](return-peak.md)

![Two native walking replays with labeled impulse and load curves](terrain-return-1061.jpg)

## Reproduce the impact and replay

From the root of gz-sim-rs, run these commands using Bash and a fresh
output directory. The reference recording comes from the shipping
controller at `fc80bd59`. A packaged installation includes the reference
under `share/gz-sim` and the three commands under `bin`.

```sh
export RUSTC_WRAPPER=
mkdir terrain-return && cd terrain-return
tar -xJf ../docs/measurements/local-manipulation/return-load-reference.tar.xz
cargo run --manifest-path ../Cargo.toml --locked --release -p gz-sim-cli \
  --example soft_touchdown_probe -- revised --return-peak=1061 --ground-reactions \
  --reference return-load-1061/result.json
cargo run --manifest-path ../Cargo.toml --locked --release -p gz-sim-cli \
  --example terrain_walk -- comparison --compare-return-peak return-load-1061 revised
cargo run --manifest-path ../Cargo.toml --locked --release -p gz-sim-cli \
  --bin gz-sim-rs -- comparison --server --replay --web-viewer 12026
```

The replay covers 19.874–20.014 s. Orange is the previous controller and
teal is the revised one. Colored dots show the upward normal force through
both feet for the current millisecond, blue marks average the previous
20 ms including this tick, and white marks standing weight. Each slider
tick moves one simulated millisecond.
[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)
· [Open this comparison in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12026%2F)

## Measuring full ground reactions

Use `--ground-reactions` with the matched probe or full walk to record
world-space linear impulses on each foot, separately for each support.
The recorder sums the native substeps on the 1 ms actuator clock. A rigid
contact patch contributes its solved tangential impulse once, including
when several sole corners touch. A twisting friction moment has units of
N·m·s and is excluded from the linear sum.

The table sums both feet's normal and friction contributions on course 1061.
The final column is the Euclidean distance between measured ground impulse
and total support inferred from the whole-body change in momentum and
gravity. The 1 ms and 20 ms windows are selected by upward normal impulse.
The slide window is selected by landing-foot tangential travel under load.

| Controller and window | End (s) | Ground impulse (world X, Y, Z), N·s | Momentum residual, N·s |
| --- | ---: | --- | ---: |
| Previous, hardest 1 ms | 19.931 | (−0.388, −0.070, 4.943) | 0.00273 |
| Revised, hardest 1 ms | 19.945 | (0.402, −0.288, 2.819) | 0.00035 |
| Previous, heaviest 20 ms | 19.950 | (−1.037, 1.617, 22.313) | 0.00956 |
| Revised, heaviest 20 ms | 19.964 | (0.129, 0.619, 19.334) | 0.00236 |
| Previous, most sliding in 20 ms | 20.576 | (0.155, −1.209, 14.214) | 0.00438 |
| Revised, most sliding in 20 ms | 20.616 | (−0.013, −1.049, 14.638) | 0.00473 |

The matched probe writes both feet's contributions and all three components
of the residual in `result.json`. The full walk records each observed pair
on the original millisecond clock. Normal-only gauges remain available in
the replay even for reference recordings made before vector reporting.

## Compare the full walk

Run the course on both source revisions in separate output directories.
In the following commands `previous-walk` holds the full `terrain_walk`
output generated on commit `fc80bd59` using the same seed and benchmark
flags. `current-walk` is a fresh directory.

```sh
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  current-walk --cushion-recontact --unseen-seed 1061 --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  current-walk --cushion-recontact --unseen-seed 1061 --previous-cushion previous-walk \
  --require-timing --return-load-step 7
```

The selected-step check requires a lower 20 ms peak, no harder 1 ms hit,
no added landing-foot slip and sustained support within the 400 ms
observation. It also verifies the complete pair of eight-step walks and
reports the separate cohort score. The current walk may enable
`--ground-reactions` when the reference predates that sensor. A
full-course comparison includes
changes to the incoming motion of later steps.

## Results across courses

Sixteen generated courses and the raised, lowered and stationary tread
controls supplied 152 landings per controller. An independent readback
checked the 26,001 native samples per walk, reset, minimum forward travel
and maximum penetration. All 152 landings reached sustained weight within
400 ms. Six landings changed on three courses. Loaded sliding decreased
on all six. The other 146 matched within 0.000000001 in the units below.

| Course and step | 1 ms impulse, N·s | 20 ms impulse, N·s | Loaded slide, mm | Sustained weight, ms |
| --- | ---: | ---: | ---: | ---: |
| 1061 step 7 | 4.943 → 2.819 | 22.239 → 19.330 | 21.047 → 20.980 | 54 → 107 |
| 1061 step 8 | 1.295 → 1.062 | 15.826 → 15.852 | 4.712 → 0.322 | 19 → 6 |
| 2017 step 7 | 3.684 → 2.982 | 21.999 → 19.294 | 18.866 → 6.953 | 82 → 102 |
| 2017 step 8 | 1.481 → 1.377 | 15.865 → 15.870 | 5.070 → 4.766 | 20 → 20 |
| 8737 step 7 | 6.075 → 3.561 | 21.818 → 19.381 | 21.984 → 16.948 | 74 → 116 |
| 8737 step 8 | 1.224 → 1.368 | 15.837 → 15.868 | 5.020 → 4.953 | 21 → 20 |

Courses 2017, 5119 and 8737 were reserved before the controller was
fixed. Across those 24 landings the largest 20 ms impulse fell from
21.999 to 19.381 N·s and mean placement error moved from 0.583 to
0.586 mm. The following step on all three affected courses had a slightly
larger 20 ms peak. On 8737 it also had a harder single tick. Earlier
sharp-return and moving-tread controls preserved their shipping results.

In two pinned-core runs per controller on course 1061, p95 time for one
simulation step was 2.277 and 2.204 ms before the change and 2.495 and
2.531 ms after it. Each controller ran once before and once after its
ordinary planting comparison. These shared-host measurements exclude
sampling and writing the trace.

On the retained 1559 control the same order reversal gave p95 times of
0.682 and 0.757 ms with the previous controller, and 1.074 and 0.591 ms
with the revised controller. The ordering varied between runs. In a
separate same-core comparison of the optional recorder on course 1061,
cushioned p95 rose by 0.82% and 1.55% with recording enabled. Ordinary
planting p95 changed by less than 0.4%. The two runs produced identical
native trajectories and replay frames with recording enabled and disabled.
