# How long does the pushed walker need smaller contact steps?

On the 5 mm platform course, the humanoid received a 60 N sideways push from 3.380 to 3.460 s. With the ordinary 1 ms solver step it fell at 7.686 s. Refining the 280 ms immediately after the force ended let it complete four placements and remain standing at 30 s on every tested grid. This interval covers 0.93% of the walk. Its outcome motivates tracking weight transfer after a disturbance. The experiment uses fixed times and tests one course. [Watch the automatic policy](humanoid-recovery-view.md) · [Read the first-stride timeline](humanoid-recovery-timeline.md)

| Fixed interval in seconds | 2 substeps | 4 substeps | 8 substeps | 16 substeps |
| --- | --- | --- | --- | --- |
| 3.460–3.569 | Recovered | Fell at 7.103 s | Fell at 6.432 s | Recovered |
| 3.460–3.589 | Fell at 6.429 s | Recovered | Fell at 6.878 s | Fell at 6.811 s |
| 3.460–3.740 | Recovered | Recovered | Recovered | Recovered |
| 3.380–3.850 | Recovered | Recovered | Recovered | Fell at 25.931 s |

The public actuator clock remained at 1 ms. Of 32 distinct interval and grid combinations, 17 crossed the platform and finished in stable double support. Both continuous fine controls, at two and four substeps per millisecond, recovered. Refining just the force pulse at four substeps ended in a fall at 7.667 s. Refining only 3.569–3.589 s kept the robot upright for 30 s, but it missed a planned placement and failed to cross.

### What changed at touchdown?

At four substeps the walks ending refinement at 3.569 and 3.589 s produced identical public traces through 3.569 s. Both right feet landed at 3.577 s. The extra 20 ms of refinement changed the first impulse from 0.1220 to 0.1288 N·s and the ten-sample total from 0.8267 to 0.4946 N·s. The shorter branch lost right-foot platform load at 5.322 s and stayed unloaded through 7 s. Its center of mass moved behind the rearmost edge of the loaded soles at 6.141 s. The longer branch lost that platform load at 5.386 s, regained it at 6.136 s and completed the walk. The outcomes reverse at two and sixteen substeps, so this short-window result is sensitive to the integration grid.

Loss and return here require 20 consecutive public samples on the same side of 0.001 N·s of vertical platform impulse. The heel comparison uses the geometry of the loaded soles projected onto world X for 20 consecutive samples. It does not measure center of pressure. A recovered walk must avoid the published fall threshold, complete all four placements, finish with both loaded heels beyond the 160 mm edge, and maintain at least 500 consecutive milliseconds of stable double support.

### Reproduce the window sweep

The archive contains the command matrix, per-run outcomes and solve counts, SHA-256 digests for the original traces, and the Rust auditor’s results. It includes three continuous controls and 33 fixed-window executions, including a repeated setting. The auditor checked each public history through its branch point and checked 43 pairs of nested intervals through the end of the shorter interval. Three additional runs with two worker threads reproduced the one-thread trace, scene, summaries and replay byte for byte. [Download the evidence and full reproduction commands](humanoid-recovery-windows.tar.xz)

The auditor rejected all 27 adverse cases, including a mismatched force, a changed incoming state, disagreement inside a shared refined interval, and incorrect native solve counts. LLVM coverage of the standalone audit executable was 246/246 lines, 420/432 regions (97.22%) and 17/17 functions. The candidate executable reproduced the entire four-substep 280 ms run byte for byte.

To reproduce the 280 ms interval with four substeps, start from the source checkout and use a fresh output directory.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli \
  --example humanoid_terrain -- target/walk-after-push --continuous --push-n=-60 \
  --landing-window 3460..3740 --reference-substeps 4
```
