<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Earlier weight transfer after a grazing foot landing

On course 1061 the right foot grazes the tread, loses support and returns.
Gazebo Rust 1.3.0 responds to each millisecond of measured foot load by
adjusting the knee's target. After a single rise and fall in load, if the foot still presses on the
tread with at most 1 N, the revised controller blends toward a filtered
load reading. A second rise of more than 1 N during unloading, or a
complete loss of contact before the weak compression, keeps the original
response for that landing. This leaves the initial hit and
the steady-load motor target intact. The native contact solver still
determines how much load each foot actually carries.

| Course 1061, step seven | Gazebo Rust 1.3.0 | Revised |
| --- | ---: | ---: |
| Start of sustained support | 107 ms | 105 ms |
| Largest bilateral upward normal impulse in 1 ms | 2.819307 N·s | 2.819307 N·s |
| Largest bilateral upward normal impulse in 20 ms | 19.329551 N·s | 19.258968 N·s |
| Loaded sliding at the right foot | 20.979574 mm | 19.166085 mm |

Both walkers matched for 19,908 native samples through support loss,
including the same 12 cached contact points. Their first physical
difference occurred at 19.956 s. Sustained support starts at the first
of 30 consecutive milliseconds carrying at least 10% of standing weight
on the landing foot. Impulse and sliding cover the entire first second
after touchdown. Sliding integrates the speed of loaded contact points,
weighted by their normal impulse. The next step began sustained support
after 6 ms in both runs and its two impulse peaks and sliding also fell.
[Replay the matched landing in gz-web-rs](earlier-support-replay.md)

## Repeat the full-course comparison

Use the installed v1.3.0 package as the reference and this checkout as the
candidate. Start in the checkout with two fresh output directories. The
example below assumes the release is extracted in a sibling directory
named `gz-sim-1.3.0`. [Download the release](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/v1.3.0)

```sh
export RUSTC_WRAPPER=
../gz-sim-1.3.0/bin/terrain_walk release-walk \
  --unseen-seed 1061 --cushion-recontact --benchmark
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  revised-walk --unseen-seed 1061 --cushion-recontact --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  revised-walk --cushion-recontact --unseen-seed 1061 \
  --previous-cushion release-walk --earlier-support-step 7 --require-timing
```

The verifier checks both complete walks, including their resets. Its
`earlier_support.steps` entries report the previous and revised
measurements for each footfall. A selected step must take weight
strictly earlier, and all eight steps must reach sustained support. Where 1.3.0 reached
sustained support, the revised foot must do so at least as soon. Both
peak impulses and loaded sliding must stay at or below their release values.
A tie on the selected step is reported separately from missing evidence.

## How the following foot changed the controller

An earlier trial filtered the reaction whenever the foot returned and its
load dropped below 1 N while still touching. On a previously unseen course
with the second tread 1 mm higher (1821719), that brought sustained load
forward from 96 to 90 ms. On the following left landing, however, the
1 ms impulse rose from 1.147 to 1.240 N·s, the 20 ms impulse rose from
15.839 to 15.863 N·s and sliding increased from 4.109 to 4.546 mm.

The two force histories explain the distinction the controller can make
at run time. On 1061 the first returning contact rose to a single peak
and decayed. On the raised tread its reaction fell and then rose again
before the patch finished unloading. The revised response keeps the
released knee command during that second compression. It uses the same
1 N resolution as touchdown detection. Terrain seed, step number and
future contact measurements play no part in the decision.

## Other terrain

| Courses | Footfalls compared | What changed from 1.3.0 |
| --- | ---: | --- |
| Sixteen retained generated courses and three moving or stationary controls | 152 | Only steps seven and eight of course 1061 changed. The other 18 replay archives matched byte for byte. |
| Nine initially reserved generated courses | 72 | Identical replay frames and measurements |
| Nine one-at-a-time 1 mm edge or height changes, including 1821719 | 72 | Identical replay frames and measurements |
| Seven fresh 2 mm terrain changes and sixteen fresh generated courses (17001–17016) | 184 | All measured support times, impact peaks and slides tied |
| A separate native sweep over 15001–15032 | 255 | All measurable landings and all 32 final states tied |

The 1 mm course that exposed the first trial's regression was used to revise
the controller. The 2 mm variants and seeds 17001–17016 were reserved before
testing that revision. The broad native sweep included one lost walk:
both walkers on 15014 crossed 0.50 rad of body tilt at 23.200 s, before
their eighth landing. That missing landing is excluded from the count.

Course 17016 completed all eight physical landings in both versions. Their
native measurements and final body states matched exactly. One command on
the 9000 ms boundary belonged to the preceding step, which the released
reporter attributed to the following step. The corrected reporter assigns
commands to the 1 ms interval they actuated. A separate condition remains:
during step seven the lateral balance controller took over before the
planted response finished. Its physical measurements are included above, although
this course does not qualify as an uninterrupted planted-response run.

## Step cost

Two 26,000-tick timed walks per build ran in release–revised–revised–release
order, pinned to the same logical CPU after the parallel course tests ended.
The 95th-percentile solve times were 2.139 and 2.161 ms on 1.3.0 and 2.177
and 2.141 ms with the revised response. The ranges overlap. The timed walks
used the recording examples with the same actuator clock and substeps.
