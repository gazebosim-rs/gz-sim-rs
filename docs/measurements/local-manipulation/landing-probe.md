<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Why the sensed foot sometimes landed in the opposite direction

In the [original terrain experiment](sensed-footholds.md), three of eleven
adjusted targets landed in the opposite direction when compared with the fixed
gait. We repeated exactly those three landings. The horizontal instruction
moved the foot forward or back as commanded in all three matched swings.
The vertical path changed when the foot hit the floor. By then the foot was
traveling backward in world X in all three cases.

![Matched native browser views and measured touchdown trajectories](landing-probe.jpg)

## From identical liftoff states

Each experiment independently rebuilds the original world, runs the original
sensed gait to the first unloaded tick of its longest swing, and then changes
the current command before the next physics solve. It checks native link poses
and velocities for all 31 bodies, all 30 joint states, targets and efforts,
both foot loads, the solver substep count and the public clock at liftoff.
Replaying the same history also preserves the solver's contact history. A
separate pair repeats the original fixed and sensed walks from time zero and
checks contact time, touchdown X and sole rise against their published values.

The following table gives the change in foot-center X at first load, in mm,
relative to disabling both current adjustments at that same liftoff. Positive
means forward. **X only** selects the sensed horizontal target. **Height only**
uses the sensed swing height and landing elevation, including a downward
landing when appropriate. With height disabled the landing stays at the takeoff
elevation and the planned peak clearance is 52 mm. Every branch retains the
same earlier placements, support height and balance policy.

| Course / step | Liftoff (ms) | Commanded X (mm) | X only | Height only | Both | Original whole-walk difference |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 127 / 1 | 933 | +12 | +12.70 | −14.74 | −3.24 | −3.24 |
| 127 / 5 | 12,940 | −12 | −11.70 | +18.44 | +4.53 | +3.78 |
| 701 / 3 | 6,995 | +12 | +0.09 | −4.43 | +0.09 | −1.44 |

On **127 / 1**, the horizontal adjustment alone placed the foot 12.70 mm
farther forward. On the same terrain, increasing the planned swing and landing
heights for the 8 mm rise delayed contact. With both adjustments
the foot was still 9.69 mm farther forward at the fixed gait's touchdown
(2.054 s). It traveled 12.93 mm backward over the next 52 ms and touched down
3.24 mm farther back.

On **127 / 5**, the sole moved from an 8 mm surface toward one at 3 mm.
The vertical adjustment alone brought contact 24 ms earlier and moved it
18.44 mm forward. With both adjustments the foot landed 30 ms earlier than
with neither. On **701 / 3**, the original two walks had different incoming
states. Their −1.44 mm reversal became a +0.09 mm shift from identical liftoff
states. At the earlier landing tick the jointly adjusted foot was 9.25 mm
farther forward, then traveled 9.16 mm back during 44 extra ms before first
load. The individual effects interact, so summing the two middle columns
does not in general predict the combined result.

## Touchdown feedback

A fifth matched swing keeps both sensed commands and enables horizontal
touchdown feedback following liftoff. The controller receives measured foot
position and velocity. Target errors below use the same sensed X target in
both modes and the first loaded native tick. Velocities are signed along
world X at the previous tick. The first positive post-apex normal impulse
and first load above 1 N occurred in the same 1 ms interval for these runs.

| Course / step | First load, original → feedback (ms) | Target error, original → feedback (mm) | Precontact velocity, original → feedback (m/s) |
| --- | ---: | ---: | ---: |
| 127 / 1 | 2,106 → 2,085 | −3.38 → −0.65 | −0.289 → −0.034 |
| 127 / 5 | 14,081 → 14,073 | +15.32 → +0.75 | −0.196 → −0.027 |
| 701 / 3 | 8,171 → 8,129 | +7.91 → +0.61 | −0.198 → +0.069 |

These three cases were selected because they previously reversed direction.
They diagnose the effect on those particular landings. On three separate
evaluation courses the mean absolute error fell from 6.65 to 0.45 mm across
24 steps. [Independent course results](touchdown-tracking.md)

## Reproduce the eighteen swings

Run from the repository root with a fresh output path.

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli \
  --example terrain_landing_probe -- landing-probe
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli --bin gz-sim-rs -- \
  landing-probe/seed-127-step-1/tracked/replay --server --replay --web-viewer 9002
```

With gz-web-rs running on port 8082, open the
[feedback replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
and press Play. To compare the same liftoff without feedback, serve the
sibling `sensed/replay` on port 9003 and open the
[original replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9003%2F).
Look at the right foot from 2.05 to 2.11 s. Every mode writes its starting
SDF, a 1 ms swing trace and native scene frames every 5 ms during the step,
with earlier history every 50 ms. `results.json` includes first reactions,
precontact velocities, positions at a common time, peak heights and the
interaction between the horizontal and vertical commands.

Six short regression tests exercise stale step overrides, a mismatched native
hand orientation, truncated measurements and a failed replay write. The full
instrumented run reproduced the uninstrumented report byte for byte. Together
with those tests it covered 500 of 504 lines (99.21%) and 966 of 1,013 regions
(95.36%) across the four example source files, including their inline tests.
Two additional runs with interrupted recording destinations raised region
coverage to 970 of 1,013 (95.76%). These figures apply to this example.
