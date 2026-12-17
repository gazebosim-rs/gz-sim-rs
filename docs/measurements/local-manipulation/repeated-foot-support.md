<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Taking weight after repeated bounces

The right foot lands at 19.911 s on course 1821719. Its first touch lasts
one millisecond. When it returns, the sole compresses several times.
The controller now distinguishes that sequence from the single compression
already handled in Gazebo Rust 1.4.0. Both controllers receive the same
1 ms actuator clock. The native solver determines the forces, contact
points and resulting motion.

The knee uses two measured compressions. The first indicates how much
of the planned 22% share the returning foot caught. A light initial touch
gives the leg up to one 22 ms motor rise time before it blends the load
signal. The second compression sets the strength of that blend. The returning
foot must also have carried at least half the standing weight on average
from the first closed return through the last loaded tick before it unloads.
This prevents a brief force spike from triggering a weight transfer. The
controller compares its peak with the robot's standing weight integrated
over one 1 ms tick. A peak below that weight keeps the released response.
Higher overload gradually increases the filter's effect. After the contact
unloads, the controller also checks that the foot has actually rebounded.
Its measured upward speed must be large enough to travel one 1.25 mm
planting stroke in two 22 ms motor rise times. The check closes when
blending would start. A sole that has already settled keeps the 1.4.0
response for the remainder of that landing.

The following foot uses the same observations to set its motor references.
It can yield to closing speed and measured normal impulse, resist sideways
motion while loaded, and damp vertical motion as planting ends. Vertical
follow-through begins above twice standing weight. These are calibrated
motor gains. The native contact solver supplies every reported impulse
and slip value. The controller has no access to terrain seeds or the
reference walk.

## The matched landing and the following step

Sustained support begins with the first of 30 consecutive milliseconds
carrying at least 10% of standing weight. Each peak below is the maximum
upward impulse over every 1 or 20 ms window in the first second after
touchdown. Each foot can peak at a different time. Loaded slip integrates
the speed of the contacting points weighted by their upward impulse.

| Step | Measurement | 1.4.0 | Revised |
| --- | --- | ---: | ---: |
| 7, right lands | Sustained support | 96 ms | 91 ms |
| | Left / right 1 ms peaks (N·s) | 0.822645 / 1.966369 | 0.822645 / 1.966369 |
| | Left / right 20 ms peaks (N·s) | 15.122347 / 9.716364 | 15.122347 / 9.691375 |
| | Combined 1 / 20 ms peaks (N·s) | 2.740109 / 19.499077 | 2.740109 / 19.497601 |
| | Left / right loaded slip (mm) | 0.127313 / 11.041673 | 0.121124 / 10.122017 |
| 8, left lands | Sustained support | 20 ms | 20 ms |
| | Left / right 1 ms peaks (N·s) | 0.777122 / 0.776796 | 0.776967 / 0.776509 |
| | Left / right 20 ms peaks (N·s) | 14.728608 / 14.149813 | 14.728333 / 14.149653 |
| | Combined 1 / 20 ms peaks (N·s) | 1.146677 / 15.838766 | 1.146607 / 15.838694 |
| | Left / right loaded slip (mm) | 4.109050 / 2.068731 | 4.100537 / 2.063093 |

The following left foot sees its highest impulse 807 ms after touchdown,
long after the first impact. Stopping the comparison at touchdown would
miss it. An earlier controller reduced right-foot sliding and reached the
same 91 ms hold, but raised that next landing's combined 1 ms peak from
1.146677 to 1.151752 N·s and left-foot sliding from 4.109050 to 4.118991 mm.

## Why two other bounces keep the 1.4.0 response

An earlier controller advanced the right-foot hold on course 3359084
from 112 to 106 ms and the left-foot hold on 23003 from 87 to 86 ms.
It reduced both feet’s sliding during the first second after touchdown,
but each bracing foot slipped later in the walk. On 3359084, the extra
left-foot motion appeared between 1.3 and 1.4 s after touchdown. On
23003, most of the extra right-foot motion appeared between 1.1 and
1.2 s. The net increases were 0.304 and 1.559 mm over 26 seconds.

The revised controller measures how much load the returning foot actually
carried before it unloaded. The average was 65.5% of standing weight on
the matched landing and 26.5% and 42.9% on the two lighter catches. The
half-weight threshold is the equal share of a standing two-foot support.
The independent comparison also measures each foot’s loaded slide from
the first through the last tick, including time outside the eight landing
windows. On both lighter catches, all 26,001 samples of ground reaction,
loaded slide, foot position and center-of-mass motion matched 1.4.0.
The right took weight at +112 ms on 3359084 and the left at +87 ms on
23003 in both versions.

On 1821719, over the full 26 seconds the left foot slid 60.701 mm
(previously 60.873 mm) and the right slid 71.293 mm (previously
72.213 mm). Each foot’s maximum 1 and 20 ms impact across the entire
walk stayed the same, as did the corresponding combined maxima.

## Terrain comparison

Both controllers completed 165 of the 166 generated courses. Across
1,320 footfalls, each foot’s 1 and 20 ms peaks and loaded slide over the
first second stayed at or below 1.4.0. The same held for the full-walk
peak impulses and each foot’s total sliding. On 164 completed courses
all eight scores and the final pose matched exactly, including all 32
courses held back until the final controller was fixed. Only the matched
course showed earlier sustained support. On course 21020 both walkers
first left the course at 17.215 s. It contributed no completed-walk
scores. [Course seeds and measurement data](repeated-foot-support.json)

The full-recording comparison uses the installed Linux 1.4.0 walker and
the source-built walker with the same terrain, 1 ms clock, native dynamics
and reset. The broader screen compares the tagged and revised joint
controllers using the same native scene and solver. The recorded subset
includes the matched landing, lighter returns and untouched terrain.
The runs share a machine and serve as physical comparisons.

## Reproduce the paired measurement

From the checkout, set `GZ140` to the extracted 1.4.0 installation and
use fresh output directories. The earlier-support check requires the
selected step to improve and rejects a larger peak or loaded sliding on
either foot at any landing.

```sh
export RUSTC_WRAPPER=
"$GZ140/bin/terrain_walk" walk-140 --unseen-seed 1821719 --cushion-recontact --benchmark
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  walk-revised --unseen-seed 1821719 --cushion-recontact --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  walk-revised --unseen-seed 1821719 --cushion-recontact --previous-cushion walk-140 \
  --earlier-support-step 7 --both-feet --require-timing
```

To check another generated course, substitute its seed in all three
commands and omit `--earlier-support-step 7` to allow ties.
[Open or regenerate the gz-web-rs replay](repeated-foot-support-replay.md)
