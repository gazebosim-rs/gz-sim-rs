<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Taking weight on a partially loaded return

On course 23003 the last left-foot landing begins at 22.913 s. The first
closed return carries 42.9% of standing weight on average. Its second
compression briefly exceeds twice standing weight. The previous controller
reserved its extra knee response for returns averaging at least half the
weight. Applying the same correction to lighter contacts advanced this
landing in an earlier experiment but made the bracing right foot slide
an additional 1.559 mm over the complete walk.

The new knee response uses the measured impulse over the closed return.
For a partial catch on the last planned foot placement, its average must reach the 22% load share
and its second peak must reach twice standing weight. A foot that fails
to recoil before the knee can respond keeps the previous motion. For a
qualifying catch the controller shortens the delay toward 17 ms as the
return approaches an equal share of standing weight. It scales the knee
response by the measured overload and the fraction of the equal share
already carried, up to a gain of 1.5. These are actuator settings. The
native solver still computes each contact impulse and the resulting body
motion at the same 1 ms actuator interval.

## Matched landing

The incoming state and contact vectors match the 1.4.0 replay. Sustained
support starts at the first of 30 consecutive milliseconds carrying at
least 10% of standing weight. Sliding integrates contact-point speed
weighted by each point’s upward impulse.

| Measurement | 1.4.0 and previous controller | Revised |
| --- | ---: | ---: |
| Sustained left-foot support after touchdown | 87 ms | 85 ms |
| Left / right peak over 1 ms, N·s | 1.886013 / 0.880610 | 1.886013 / 0.880610 |
| Left / right peak over 20 ms, N·s | 12.533620 / 15.259412 | 12.463848 / 15.259412 |
| Combined peak over 1 / 20 ms, N·s | 2.678271 / 19.031527 | 2.678271 / 19.029825 |
| Left / right sliding in the first second, mm | 25.357958 / 0.158267 | 24.784032 / 0.132551 |
| Left / right sliding over 26 seconds, mm | 78.701456 / 48.274156 | 78.127525 / 48.182793 |

At +60 ms the left foot had briefly accumulated 0.062410 mm more travel
than the release. It recovered this difference and finished 0.573931 mm
below the release. The right foot finished 0.091363 mm below. The
comparison requires each foot’s first-second and full-walk totals to hold,
and reports short-lived increases so they remain visible.

The lighter right-foot catch on course 3359084 has a second peak of 1.94
times standing weight. Of 112 candidate responses tested there, 105 reduced
time to support and none passed every full-walk and landing measurement.
It keeps the 112 ms hold from 1.4.0. The previously improved right-foot
landing on 1821719 still takes weight in 91 ms, compared with 96 ms in
1.4.0. [Watch the matched left landing and bracing foot](light-foot-return-replay.md)

## The same landing with a ninth step

Extending the authored gait by one placement on the same terrain turns the
eighth catch into a transfer between moving feet. The 1.4.0 and previous
controllers agree on all 29,001 native samples of this walk. Without a gait
check, the revised knee still took weight at +85 ms, but the right foot slid
0.169052 mm farther over the walk. The left foot’s peak 20 ms impulse rose
from 16.036817 to 16.041808 N·s before the ninth touchdown. The right foot
overtook its reference sliding distance for the rest of the walk at 26.533 s.

Of 499 tested settings, 459 advanced the eighth landing and 245 also met its
impact and sliding limits. Eleven of those passed the whole-walk totals and
peaks. All eleven failed at least one ninth-landing limit. The controller now
applies the lighter response only when the foot is landing into a planned
stand. A moving partial catch retains the prior knee response, and a return
carrying an equal share can still engage the stronger response on either gait.
On the nine-step fixture, the guarded walker reproduces both reference holds
(87 ms on the left and 21 ms on the next right landing), impacts and sliding.
On the sixteen additional nine-step terrains (27001–27016), all three
controllers completed 16 courses and produced identical results on each terrain.
[Watch the ninth step in gz-web-rs](light-foot-return-moving-preview.md)

## Terrain results

The released, previous and revised controllers each completed 196 of 198
courses. All 1,568 scored landings passed against both references. Both
feet’s full-walk loaded slide and each independent and combined 1 and
20 ms impact peak also passed on every completed course. Course 23003 was
the only change from the previous controller. Of the 32 courses reserved
before tuning, 31 completed with unchanged scores and final poses.
All three controllers first left the course at 23.241 s on the remaining
held-out course (26011), and at 17.215 s on retained course 21020.

The native screen uses the three joint controllers with the same Bevy
scene and solver. The full-rate recording comparison uses the public
1.4.0 Linux executable, the preceding native walker and the new walker.
Its 46-course subset includes two untouched terrains, both matched
landings, the lighter right-foot control and the single-compression
control. Each walker repeats its course after a reset. [Seeds and numerical results](light-foot-return.json)

## Reproduce the comparison

Set `GZ140` to the extracted 1.4.0 Linux installation. Use fresh output
directories. Both walkers simulate the same terrain, repeat the walk after
reset and write full-rate reaction and loaded-slip measurements.

```sh
export RUSTC_WRAPPER=
"$GZ140/bin/terrain_walk" public-walk --unseen-seed 23003 --cushion-recontact --benchmark
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  current-walk --unseen-seed 23003 --cushion-recontact --benchmark
cargo run --locked --release -p gz-sim-cli --example verify_footholds -- \
  current-walk --unseen-seed 23003 --cushion-recontact --previous-cushion public-walk \
  --earlier-support-step 8 --both-feet --require-timing
```

In the JSON result, `whole_course_peak_impulses` includes each foot’s own
1 and 20 ms maxima and the maximum of their sum. The `left_right_history`
under `whole_course_loaded_slip` gives the first positive excess, its
largest value, and when an excess that lasts to the end began. Times are
absolute simulation milliseconds. A brief excess that is later recovered
appears in the history even if the full-walk total passes. The improved
left-foot landing is the final step on 23003. Its remaining 3.087 s
measure the transition to quiet standing. The next control problem is to transfer weight sooner during continued walking
while preserving the following foot’s impact and sliding limits.
