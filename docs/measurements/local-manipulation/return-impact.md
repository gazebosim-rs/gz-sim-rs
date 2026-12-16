<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Softening a foot's return to the ground

These measurements cover the original cushion at commit `eb756a08`.
[Compare it with the revised controller on the sharpest return](return-peak.md).

The planted walker sometimes grazes a tread, loses its load and strikes the
ground again while the standing leg is still pushing upward. These trials
compare two 75 kg floating-base humanoids on the same terrain. The orange
walker uses the planted gait. The teal walker can change its motor references
when the foot loses its load. Both use a 1 ms actuator clock and the same
adaptive native contact solver.

The response uses the first observed loss of load after touchdown. If the
foot is moving down faster than 0.100 m/s, the controller can briefly
extend the leg to recover support and let it yield as the load builds.
The response reaches full strength at 0.115 m/s. It uses the last measured
landing-foot impulse and a filtered estimate of both feet’s impulse above
standing weight. The motor adjustment ramps in over 22 ms and fades out by
150 ms. The robot’s mass and gravity set the standing load for each tick.

![gz-web-rs views of three unfamiliar courses and the raised, lowered and stationary treads](return-impact-courses.jpg)

## Run the walking comparison

Use a fresh directory for each run. The release build also records timing.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  return-walk --cushion-recontact --unseen-seed 1373 --benchmark
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  return-walk/seed-1373/comparison-replay --server --replay --web-viewer 9002
```

Start the frontend and open the paired replay. At each touchdown the white
bar marks the force needed to support the robot standing still. The colored
sphere shows both feet's mean upward normal force over the latest complete
20 ms window. The colored bar shows the largest such force so far, including
peaks between display frames. One body weight corresponds to 16 cm on this
scale. The replay samples poses every 50 ms and follows each landing for one
second. [Start gz-web-rs](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)
· [Open the paired replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

Use `--tread-change lower` in place of the seed to lower a tread by 3 mm
while the first foot is in the air. The same option accepts `raise` (6 mm)
and `steady`. Serve the output's `comparison-replay` directly for those cases.
Use `--baseline-first` to reverse the order of a pair. The individual SDFs,
step measurements, timings, native poses and full-rate contact data are in
the `planted` and `cushioned` directories.

## Read the force and slide measurements

Each foot's reading sums the vertical component of its normal impulses from
the four treads. A loaded tick delivers more than 0.001 N·s (1 N averaged over
1 ms). For a 75 kg walker at rest the two feet together deliver 14.715 N·s
in 20 ms. The total vertical support implied by motion over the same interval
is mass times the change in vertical center-of-mass velocity plus the
gravitational impulse. This second measurement includes vertical friction
at edges and also reflects numerical integration error.

For each foot the contact log records the speed of tangential motion at the
closest geometric point on each support at the end of a tick. The
full-rate log records the mean of these speeds, weighted by each tread's
positive upward normal impulse over the completed tick, including the native
substeps. Integrating these speeds gives an estimate of sliding at the observed
contact points. Forward drift of the foot
origin includes flight and rotation as well as sliding.

The matched experiment starts both walkers from the same dynamic state
through the first unloaded interval after a touchdown. It enables the
cushion on just the selected step, immediately after observing the first
unloaded interval. Enabling the per-step override later starts observation at
that point. Full-course comparisons enable it across
the walk and include any change to later incoming states.


## Two landings from the same incoming state

On course 1373 the foot regained contact **21 ms sooner**. Over the first
20 ms of that return the ground delivered 13.778 N·s across both feet, down
from 19.203 N·s. On the lowered tread the foot regained contact **26 ms
sooner** and the corresponding impulse fell from 21.288 to 18.602 N·s.
The largest 20 ms push anywhere in the following second dropped in both
cases, including the independent estimate from whole-body motion.

Both landings had a sharper single-millisecond spike. Loaded sliding on the
returning foot fell from 45.56 to 22.42 mm on the generated course and rose
from 11.61 to 31.03 mm on the lowered tread. On the lowered tread the foot
spent 65 ms unloaded over the first second, down from 230 ms.
[Inspect both feet and each return in gz-web-rs](return-impact-probe.md)

## Walking the complete courses

Each course uses eight alternating steps. The table shows the largest sum
of left and right upward normal impulses over any 20 consecutive milliseconds
in the first second after each touchdown. Each course ran in both orders,
with a full replay after resetting each individual walk.

| Course | Planted (N·s) | Cushioned (N·s) |
|---|---:|---:|
| Previous 1373 | 20.377 | 19.604 |
| Previous 3259 | 17.999 | 17.999 |
| Previous 8087 | 17.642 | 17.642 |
| New 1559 | 21.040 | 20.321 |
| New 3167 | 19.370 | 19.370 |
| New 6863 | 20.969 | 20.183 |
| Raised tread | 17.270 | 17.270 |
| Lowered tread | 21.307 | 20.208 |
| Stationary tread | 17.272 | 17.272 |

Across the three new courses, the arriving foot established sustained support
by 63 ms on all 24 landings. Mean forward placement error was 0.418 mm with
either controller.
The worst motion-inferred 20 ms impulse fell from 21.015 to 20.282 N·s.
Estimated loaded slide of the landing foot averaged 17.24 and 16.82 mm,
respectively. On course 1559 the largest single-millisecond reading rose
from 3.057 to 5.530 N·s. The worst 1 ms reading across the three new
courses with the planted controller was 3.587 N·s, on 6863.

On the familiar courses the worst 20 ms impulse fell by 3.8%. Step 6 on
1373 improved, but the changed trajectory increased step 7’s peak by
2.030 N·s. It became that walk’s heaviest step. The raised and stationary
tread gaits recorded identical motion in the two lanes because their feet
did not meet the trigger.

[Reproduce the cohort scores, failure checks and command readback](recontact-validation.md)

## Time per physics step

Each timing covers 26,000 calls to advance the native world by 1 ms. The timer ends before recording or drawing the frame. Both orders ran serially on the same CPU core. Each table entry is the mean of the three courses’ own 95th-percentile step times, in microseconds.

| Course group | Run order | Planted (µs) | Cushioned (µs) | Change (µs) |
|---|---|---:|---:|---:|
| Previous | Planted first | 775 | 815 | +40 |
| Previous | Cushioned first | 705 | 722 | +17 |
| New | Planted first | 1196 | 1172 | -23 |
| New | Cushioned first | 1315 | 1141 | -173 |

The descending foot on the lowered tread activated more fine contact steps. Over that walk the number of refined ticks rose from 3,599 to 3,850. The tread trials ran concurrently on separate cores, and timings include machine load. The packaged verifier reports each course separately.
