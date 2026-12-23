# Local physics worklog

## 2026-12-22 — v2.1.1 twelve-step walking release

The comparison starts from main `c214fa0f` on course 23003. A direct
extension of the eleven-step feedback raised the combined 20 ms impulse to
16.13585 N·s at the twelfth landing. Its largest load on the bracing foot
started in the first 20 ms after touchdown. The correction lets the bracing
knee yield by up to 0.25 mm in proportion to both feet's measured loads.
As the new foot takes weight, it damps roll and follows the first loaded
footprint along its forward axis. Lateral motion is left to the walking gait.
Only a measured sequence of loaded handoffs enables this final correction.
Starting from the same state on step 12, allowing the bracing knee to yield
by itself brought support forward 1 ms but still gave 2.019 mm of left-foot
travel. Holding the forward footprint alone brought travel below the
baseline, but the bracing foot still had a higher 20 ms impulse. This
comparison uses the same motors and physics clock in all four cases.

On the twelve-step walk, support began 4, 1, 1 and 1 ms sooner on
steps 8, 9, 10 and 12. On step 12 the delay from touchdown fell from 46 to
45 ms. The combined 1 ms impulse fell from 1.080392 to 1.043530 N·s and
the 20 ms impulse fell from 16.120640 to 16.044958 N·s. The left and
right feet slid 1.978 and 5.173 mm over that landing's first second,
down from 2.004 and 5.193 mm. The held weight is 10% of body weight for
30 consecutive milliseconds. The verifier checks both feet separately
and their combined impulses, loaded travel, first contact, motor targets
and reset. It still reads the previous three-step controller recordings.
[Replay and measurements](measurements/local-manipulation/twelfth-landing.md).

On the matched twelve-step course, a build of the published v2.1.0 tag
reproduced both main recordings, including each tick’s ground impulses,
foot travel, touchdown history and poses. The new release also passed the
same earlier-support comparison directly against v2.1.0.

The native readbacks matched current main through 22.960 s. In the
terminal intervention, the two controllers still had identical measured
motion and ground reactions at touchdown (35.041 s). Their first differing
impulse was the next millisecond. Whole-walk loaded travel fell from
99.796 to 99.013 mm on the left and 61.301 to 60.982 mm on the right.
During uninterrupted right-foot support more than two seconds after
landings 9 and 11, two 20 ms support loads rose by less than 0.02%.
[Matched-state and individual-foot evidence](measurements/local-manipulation/twelfth-landing-measurements.json).

All 354 paired course comparisons completed. The twelve-step matched walk
was the only changed result. Both builds completed 352 walks and reproduced
the same 2 existing falls. All eight newly reserved terrains matched
at both walk lengths, as did four changes to the height of the middle tread.
Two low-wait timing runs per controller measured whole-walk p95 of
2.249/2.235 ms on main and
2.371/2.247 ms on the release.
During the first second of the twelfth landing, the corresponding p95 values
were 0.582/0.578 and 0.604/0.802 ms.
The Linux package includes the two controllers, course verifier and both
replays. [Numbered release and qualification](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/v2.1.1).

The next walking phase is to test whether the measured support on both
feet can select safe handoffs over longer walks and on additional terrain.

## 2026-12-22 — Taking weight with three more placements ahead

On the eleven-step course 23003, the released main controller at
`01ef2cfa` and the new controller reached the eighth landing from the
same state. Steps 8–11 held at least 10% of body weight for 30 ms after
87, 21, 63 and 37 ms before the change, and 83, 20, 62 and 37 ms after it.
The foot that lands last now damps its measured rotation about the sole's
long axis when loaded. Its 1 ms peak fell from 0.783981 to 0.777594 N·s.
The simultaneous two-foot peak fell from 1.176124 to 1.132184 N·s. In
the first second of that landing the left and right feet slid 5.775 and
0.402 mm, down from 5.812 and 0.418 mm.

The eleven-step native test checks both feet's sliding and 1 ms and 20 ms
impulses on all four affected landings. The recorder also reports when
each individual foot reaches its peak. An independent replay check matches
the servo references to the preceding solved load, orientation and velocity
on each tick. It accepts the archived ten-step recording and rejects stale
or forged motor commands. The twelve-step run on the same terrain and an
eleven-step run on unseen terrain (seed 20261223) also passed the full-rate
comparison. Both eleven-step lanes reproduced their runs after reset. [View the comparison and run the example](measurements/local-manipulation/longer-walking-support.md).

The qualification covered 338 paired courses with eight through twelve steps.
The matched eleven-step course was the only changed outcome. The other 337
matched their references, including 2 existing falls. The eight newly
selected terrains matched on both walk lengths, as did four changes to the
height of the middle tread. Two low-wait timing runs per controller measured a whole-walk p95 of 2.193, 2.188 ms on main and 2.186, 2.197 ms on the candidate. These shared-workstation measurements do not establish a speedup.
[Measurements and course seeds](measurements/local-manipulation/longer-walking-qualification.json).

The next phase is the fourth following placement. Applying the same change
over the longer horizon raised the twelfth landing's combined 20 ms push
and the travel of one foot in the exploratory run. The controller therefore
keeps the earlier policy when four or more placements remain.

## 2026-12-22 — Walking with the current friction and drive changes

This integration is based on main `a363705f`, which includes the wheel
drive correction, zero torsional friction handling and optional Fuel
downloads. The walking controller and contact test come from `24d42caa`.
That revision passed both local coverage gates, the offline Ubuntu package
comparison and 60 repetitions of the corrected contact test. Its hosted
native tests passed, but a renderer worker exhausted its coverage upload
budget. The earlier measurements below refer to their original revisions.
The qualification for this combined checkout repeats the 322 paired courses
with the new main physics and verifies the packaged matched landing against
release 2.0.0.

## 2026-12-22 — Walking integration on current main

The [first integrated commit](https://github.com/gazebosim-rs/gz-sim-rs/commit/a4402622fd543163cec165bff3e12df30ea2bb46)
passed local checks with 96.82% changed production line coverage in both builds.
Its Ubuntu 24.04 package reproduced both recorded lanes on course 23003.
A new ten-step course, seed 20261222, also matched release 2.0.0 at every
footfall and all 32,001 contact samples per lane. This course was selected
after the walking commit was published and is separate from the 322 below.

The [hosted run](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/51058319211)
exposed a race in the wire contact test. Closing the session while a previous
clock publication was queued could change a failure counter during the reset
assertion. The test now waits for a declaration receipt from the same worker
before closing the session. It still checks every failure counter and requires
the same reset refusal. The renderer shard also ran out of time to retain its
coverage evidence on that run.


The preceding review at `65ff7615` passed the local coverage gates and its Ubuntu
package comparison. Its [last hosted run](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/50884580389)
timed out on a renderer verification job. This integration starts from main
`3870c878`, which shares renderer compiler caches and balances CI workloads.
The walking controller, simulator, recorder, verifier and locked dependencies
are identical to the qualified physics revision. The only intervening change in
the Rust crates is a serial-transfer pressure test. The 322 course comparisons
below retain their original attribution. The next physics phase is earlier
support when three or more placements remain.

## 2026-12-21 — Weight transfer with further steps ahead

On course 23003 the last three landings of a ten-step walk held at least
10% of body weight for 30 ms after 83, 20 and 62 ms. Both 2.0.0 and the
preceding main build took 87, 21 and 63 ms. Both feet arrived at the eighth
landing from the same state at 22.912 s. The motors now respond to the
measured load two placements before the walk ends. On the final step the
returning foot uses its measured footprint to resist sliding. Whole-walk
loaded travel fell from 90.094 to 89.423 mm on the left and from 55.135
to 54.895 mm on the right. Neither foot’s 1 ms or 20 ms impact increased.

The 48 reserved walks over unseen terrain matched the preceding controller.
Twelve small changes to the middle tread and two extra raised final treads
also matched. Full-rate motor and contact verification covered 141 paired
landings on 13 courses. The verifier rejected seven damaged or stale
recordings. On the shared workstation the p95 cost of a native tick was
3.74–3.84 ms with the change and 3.58–3.76 ms before it. These measurements
do not establish a speed improvement.

Across all 322 course and length comparisons with eight to twelve placements,
319 completed walks and two known eight-step falls reproduced their reference
outcomes. Course 23003 at ten steps was the only changed walk. Both the tag
and the previous main build produced the same reference on course 23003 at
all five lengths. The integrated build with the fixed-joint sensor passed
the [hosted physics and integration checks](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/50850978457).
Installing the Linux checkpoint in Ubuntu 24.04 reproduced the native
trajectories, contact traces and replay files for both walking lanes.

The next phase is earlier support with three or more placements ahead.
Extending the two-placement response directly increased later impact in
development trials. Keep checking both feet through the rest of the walk.
[Measured course, timing and verification results](measurements/local-manipulation/cruising-foot-qualification.json) ·
[Side-by-side replay and run instructions](measurements/local-manipulation/cruising-foot-replay.md)

## 2026-12-17 — Bearing weight before the final walking transfer

The native knee and bracing ankle now help a partially loaded returning foot
when one planned placement follows. On the matched ninth-step course, the
left foot sustained weight at +83 ms versus +87 ms in 1.4.0 and the previous
controller. The next right-foot landing reached the same threshold at +20 ms
versus +21 ms. The two-foot 1 ms peak at the left landing held at 2.678271 N·s.
Whole-walk loaded sliding fell from 83.394 to 82.780 mm on the left and from
52.042 to 51.840 mm on the right. The verifier checks the incoming state,
actual joint references and both feet’s 1/20 ms peaks and sliding on each
landing and over the full walk.

The control is limited to the transition with one further moving placement.
A broader experiment captured the sole position on return and passed the
tenth landing, but increased the bracing foot’s 1 ms impact on the eleventh.
It was declined. On the matched 10-, 11- and 12-step walks, the selected
policy reproduces the released dynamics and motor traces byte for byte over
105,000 intervals. The next physics milestone is earlier weight transfer
during continued cruising without shifting impact to a later footfall.

All 48 reserved nine- and ten-step courses matched the preceding
controller on both feet. On retained nine-step course 1821719 its small
increase over 1.4.0 at the last landing predates this phase. On the matched
development course, both feet slid less over each affected landing despite
a transient 0.064 mm increase on the left. The full-walk p95 step-time
ranges overlap on this shared host.
[Course qualification](measurements/local-manipulation/walking-foot-qualification.json) ·
[Replay](measurements/local-manipulation/walking-foot-replay.md) ·
[Scope and measurements](measurements/local-manipulation/walking-foot-horizon.md)

The walking commit passed both local coverage profiles (97.13% and 97.38%
lines, 96.45% and 96.06% regions) and all
[hosted checks](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/50116995226).
The integration with the concurrently landed joint-reaction sensor uses
main commit `e86a2836` and retains its coverage-object checks.

## 2026-12-17 — Ubuntu package downloads before installation

On the merged walking and joint-sensor tree, a hosted runner fetched
27.6 MB of signed package indexes in two seconds. It then stalled while
fetching packages for the Vulkan driver and the compiler dependencies.
The final download line identified the 17.5 MB Mesa Vulkan package.
The bootstrap now downloads the complete APT plan into a private archive
directory before it starts installing. A stalled download can use the other
ranked Ubuntu host within the original time limit. The installation uses
only the successfully authenticated attempt’s local packages.

Two Ubuntu 24.04 containers ran the exact workflow. The healthy install
took 5.31 s. Throttling the first mirror left a real 16,035-byte partial
package. The alternate fetched a fresh signed set and finished in 70.45 s.
Both paths verified four signed releases, 15 indexes and 13 Debian packages,
then installed 12 upgrades and one new package with network sockets blocked
during installation.
[Hosted diagnostic](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/50128235194) ·
[Bootstrap policy](TESTING.md#runner-local-ubuntu-mirror-selection)

## 2026-12-17 — Ubuntu provisioning for foot-support qualification

Runs 50071993349 and 50081279667 timed out fetching package indexes on
different hosted runners. Both stopped before the affected runner reached
the simulator tests. Producers now choose a responsive Ubuntu archive using
a bounded range measurement and can retry a timed-out update once on another
archive. APT still authenticates the full indexes and packages. The
original verification deadline and full physics and rendering gates apply.
[Provisioning and regression tests](TESTING.md#runner-local-ubuntu-mirror-selection)

## 2026-12-17 — Lighter foot returns and bracing-foot slide

Use the right-foot landing on 3359084 and the left-foot landing on 23003
as development cases. Their 1.4.0 holds start at 112 and 87 ms. Preserve
the previous 96 to 91 ms improvement on 1821719. Score both feet’s peak
impulse over 1 and 20 ms, their combined peaks, and the distance each
foot slides while loaded. Compare every landing and the complete 26-second
walk. Keep the prior 166 courses and reserve consecutive seeds
26001–26032 for evaluation after the new motor response is fixed. Record
the first and peak excess sliding and whether it persists to the end of
the walk so that a late cost can be traced to its actual simulation tick.

On 23003, using the measured mean load and second compression peak
advanced the left-foot hold from 87 to 85 ms. The combined 1 ms landing
peak tied 1.4.0 at 2.678271 N·s. At +60 ms the left foot had briefly
accumulated 0.062410 mm more sliding. Over 26 seconds the left slid
0.573931 mm less and the bracing right foot slid 0.091363 mm less.
A native regression checks the real motor, sustained hold, all six
landing peaks and both feet’s later sliding. The right-foot 3359084
case retains its 112 ms hold after all 112 tested responses failed
at least one criterion, including 105 that reached support sooner.

All three controllers completed 196 of 198 terrains. All 1,568 measured
landings passed. Compared with the previous controller, 195 completed
courses reproduced every measured score and final pose. All 31 completed
new terrains tied. The remaining new terrain (26011) left the tread at
23.241 s, and retained case 21020 at 17.215 s, in each cushioned walker.
The independent verifier now reconstructs the versioned knee response,
checks whole-walk peaks, and locates a transient or persistent increase in
each foot’s cumulative sliding.

Extending the same gait by one step exposed a later cost. An unrestricted
partial catch added 0.169052 mm of right-foot sliding and 0.004991 N·s
to the left foot’s whole-walk 20 ms peak. Of 499 candidate settings,
eleven both accepted weight sooner and passed the eighth landing and
whole-walk limits. All eleven missed a limit on the ninth landing.
The controller uses the lighter response when the plan ends in standing
and preserves the former moving-step response otherwise. The guarded
nine-step run matches both the published and previous walkers’ impulses,
sliding and hold times. Sixteen additional nine-step terrains also reproduced
the same result on all three controllers. The recording marks the new gait-aware knee law
so an old trace cannot pass as current. The next local phase is to improve
weight transfer during continued walking while keeping the following foot
within its measured limits. [Nine-step replay](measurements/local-manipulation/light-foot-return-moving-preview.md) · [Measurements and seeds](measurements/local-manipulation/light-foot-return.md)
· [Touchdown and later bracing-foot replay](measurements/local-manipulation/light-foot-return-replay.md)

## 2026-12-16 — Weight acceptance after repeated bounces

Compare against the published 1.4.0 Linux walker on course 1821719, step
seven. The right foot first sustains 10% of body weight for 30 consecutive
milliseconds at +96 ms. Score each foot and their summed upward impulses
over 1 and 20 ms, plus each foot's loaded sliding over the first second
of every landing, including the following left step. Keep 1061 as the
single-compression control. Before tuning, reserve all twelve possible
two-edge ±1 mm perturbations of the failing course and consecutive unseen
seeds 19001–19008. Generate the release reference with the installed binary
and assess the held-out courses after fixing the controller.

The returning sole produced a second compression before it unloaded. An
asymmetric filter made the landing foot settle in 91 ms and reduced its
sliding by 0.920 mm, but the next landing slid 0.010 mm farther and hit
0.0051 N·s harder. The selected trial retained that 91 ms response and
damped the next foot during weight transfer. All per-foot and summed peak
impulses and both slip distances passed on the full one-second matched
windows. The subsequent left step still took weight after 20 ms. Freeze
this law before opening the reserved walks and reproduce the result in
the production walker. [Measurements](measurements/local-manipulation/repeated-foot-support.md)
· [Watch in gz-web-rs](measurements/local-manipulation/repeated-foot-support-replay.md)

In the first frozen native comparison all 20 held-out courses tied. To
look for other contacts that engage the response, extend the blind check
to consecutive seeds 21001–21032, with the same controller. Repeat any
changed outcome with the actual public 1.4.0 binary and the production
walker. Record falls and missing landings separately.

The expansion exposed a regression on 21014. The right foot took weight
4 ms sooner, but the left bracing foot slid 0.012 mm farther and the right
foot slid 0.019 mm farther on the following step. This trial failed the
bilateral gate. Inspect the two measured bounce histories and reserve six
single-edge ±1 mm variants of 21014 plus all of 22001–22032 for evaluation
after the correction. Keep 21014 as a development regression.

The overload check restored all eight 21014 landings to the 1.4.0
values. On fresh terrain, removing 1 mm from the final tread (3359084)
produced a load-bearing return. It settled in 106 rather than 112 ms, but
the bracing foot slid an extra 0.000612 mm and the next 20 ms combined
peak rose 0.001493 N·s. This second trial also failed. Its reloading pulse
carried 1.94 times standing weight versus 2.67 on the original matched
landing. Investigate an overload-dependent response. Reserve all six admissible
±1 mm corners of the three deck-edge coordinates around 3359084 (the
other two would make the last tread 128 mm long, below the 130 mm minimum) and
consecutive seeds 23001–23016 for independent testing.

Scaling the response to the overload resolved both right-foot landings.
On 3359084 it advanced the hold by 6 ms and cut the 20 ms combined peak
by 0.496 N·s. In the 22-course blind comparison a left-foot bounce on
23003 reached its hold 1 ms sooner and both feet slid less, but the other
foot's 20 ms peak rose by 0.020133 N·s. Keep this left landing in the
regression set. Reserve 24001–24016 before testing a correction.

Delaying load filtering after a light first touch restored the left-foot
check on 23003. It now holds at 86 ms, with a smaller combined 20 ms hit
and less sliding on both feet. On course 24003 the 1.4.0 foot was already
settling at 58 ms. The trial did not advance the hold, and the opposite
foot's 20 ms peak rose 0.012917 N·s. A full-rate trace distinguishes this
landing before the first revised command: its strongest upward recoil
after the weak contact was 0.0227 m/s, versus 0.0434–0.0451 m/s on the
three bounces that benefited. Only enable the revised response when a
second measurable recoil, observed before the blend begins, could lift
the sole through the ordinary planting stroke within two motor rise times.
Recheck all 134 courses, including the 24003 regression, under the frozen law.

The recoil check passed all 1,064 one-second landing windows across 133
completed courses. A wider audit of the full 26-second contact histories
then rejected it. The bracing foot accumulated an extra 0.304 mm on
3359084 and 1.559 mm on 23003. Both increases began more than a second
after touchdown. The matched 1821719 walk reduced total loaded sliding
on each foot. Add a separate whole-walk check for each foot, including
motion between landings and after the last step. Reserve 25001–25032 as
32 new consecutive generated courses before testing the next controller.

The accepted motor response requires a closed return that carried at
least half the standing weight on average before the weak unload. The
matched right foot held at 91 ms versus 96 ms in 1.4.0. Over 26 seconds,
loaded slide fell by 0.171 mm on the left and 0.920 mm on the right.
Both lighter catches now reproduce the release at every physical tick.
Of 166 generated courses, 165 finished. All 1,320 scored landings and
both whole-walk sliding distances passed, as did peak 1 and 20 ms
impulses for each foot and their sum. All 32 newly reserved courses tied
the release. Course 21020 left the tread at 17.215 s in both versions.
A second check with complete logs from 44 paired CLI runs independently
verified 352 landings, reset and the motor commands. Deliberately altering
foot velocity or the successor command invalidated the recording. The
first repository run covered 217 of 237 changed production lines. Add a
regression for the matched native walk and its successor through the
public recording path. The next local target is to help the lighter
catches without passing sliding on to the bracing foot later in the step.
[Measurements and seeds](measurements/local-manipulation/repeated-foot-support.json)
· [Replay and reproduction](measurements/local-manipulation/repeated-foot-support-replay.md)

## 2026-12-16 — Gazebo Rust 1.4.0 local physics release

Package the earlier-support controller, independent scorer, the 1.3.0
matched reference and the side-by-side gz-web-rs replay. Keep existing
Rust callers and release recordings compatible. Compare the installed
walker with the actual 1.3.0 binary on the matched landing and raised
tread, verify the Linux archive offline, and repeat the checks after
downloading the public asset. [Run the local release](LOCAL_CPU_MVP.md)

## 2026-12-16 — Earlier sustained foot support

Use the public 1.3.0 Linux release at `66a10041` as the comparator. From
the same contact state on course 1061 step seven, bring the right foot to
sustained weight before 107 ms while keeping the first-second 1 ms and
20 ms peak impulses and loaded sliding at or below their release values.
Check subsequent steps as well as the matched landing. Reserve courses
2297, 5501, 9161, 2719, 6043, 9283, 3539, 6389 and 9901 for evaluation
after the controller is fixed. Also reserve the nine possible one-at-a-time
1 mm perturbations of the three 1061 deck edges and two heights within
the generator domain. Select the first seed from 10,000 upward that
exactly represents each geometry, independently of walk outcomes.
Measure the same outcomes per landing,
check completed walks and reset, and replay the paired native results.

The first seven completed reserved walks had identical outcome summaries.
To test how often the light-contact response engages, extend the blind
comparison to every seed from 15001 to 15032 inclusive with the controller
already fixed. Compare all eight landings in both native runs, then run the
full recording and reset checks on courses with changed outcomes.

The first trial exposed a regression on the next footfall when the second
tread was 1 mm higher. The right foot took weight 6 ms sooner, but the left
foot's 1 ms impulse rose 0.0933 N·s and its loaded sliding rose 0.4371 mm.
The final controller filters a single unloading pulse and leaves a second
compression to the previous response. From the same 19,908 native samples
and 12 cached contacts on 1061 step seven, support began 2 ms sooner,
the 1 ms peak tied, the 20 ms peak fell 0.071 N·s, and loaded slide fell
1.813 mm. Before assessing this change, reserve the seven admissible
single-coordinate 2 mm variants and seeds 17001 through 17016 as fresh
tests. [Measurements and reproduction](measurements/local-manipulation/earlier-foot-support.md)
· [Watch the two feet in gz-web-rs](measurements/local-manipulation/earlier-support-replay.md)

The 92-course comparison covered 735 measurable footfalls. Only the two
landings on 1061 changed. The first trial's raised-tread regression
disappeared, and the other 36 complete recordings in the original
37-course comparison matched the release frame for frame. All 255
measurable footfalls in the 32-course sweep matched. Both walkers lost
balance before the eighth landing on 15014. Course 17016 finished upright
in both versions and exposed a recorder bug at 9000 ms. The corrected
reporter assigns all 669 step-three commands to the proper foot and keeps
the interruption by lateral balance recovery on step seven visible in
the independent verifier. Next, target the repeated-compression landings
on which the controller retains the release response.

## 2026-12-16 — Local terrain walking release cycle

Begin at `fc80bd59`. Course 1061's right foot first touches at 19.906 s.
With the current opt-in controller its worst 20 ms normal impulse is
22.239 N·s, its 1 ms peak is 4.943 N·s, and its loaded contact points
slide 21.047 mm in the next second. Compare from the same incident state
and retained contact history. Aim to reduce that 20 ms push without a
harder single tick or more sliding. Preserve the 1559 sharp-return result,
the preceding matched strikes, ordinary planting, completed steps and reset.
Measure per-foot normal and friction impulses and compare total 3D support
with whole-body momentum plus gravity. Use all earlier cohorts and retain
2017, 5119 and 8737 for evaluation after the controller is fixed. Record
p95 in both run orders, and check the new replay in gz-web-rs.

The revised controller stops searching downward once excess descent
exceeds one planting stroke. From 19,908 matched samples and 12 retained
contact points, the 1 ms peak fell to 2.819 N·s and the 20 ms peak to
19.330 N·s. Loaded slide was 20.980 mm. Sustained support moved from 54
to 107 ms. The optional native recorder now reports normal and linear
friction impulses per foot and support. Independent Rust readback checked
36 impulse and sliding windows against the recorder and whole-body
momentum. The largest three-axis balance residual was 0.02744 N·s.

All 152 landings per controller passed the reset and sustained-weight
checks. Six landings changed across three courses and all six slid less.
On the reserved courses the worst 20 ms impulse fell from 21.999 to
19.381 N·s. The following step on each affected course had a slightly
larger 20 ms peak. The matched course also cost more per step in both
timing runs. The Linux package recipe includes a previous-controller
recording, matched probe and full-walk verifier. The replay shows each
millisecond in gz-web-rs. The next local iteration targets earlier weight
transfer while retaining the peak and sliding improvements.
[Measurements, timing and replay](measurements/local-manipulation/terrain-return-load.md)

The first clean package build compiled all 25 executables and caught a
stale license binding for the locked sdformat revision. Its LICENSE was
unchanged but its NOTICE had changed. The corrected packager reads both
files from the exact source that produced its binaries. The installed
verifier also caught a difference between old and new recording formats.
At tick zero, both formats have zero solved ground reactions. The verifier
accepts the optional empty sensor reading, rejects malformed or nonempty
readings, and still compares every other initial state field. The mixed
recording passed the matched landing check with the same measured values.

## 2026-12-16 — Reducing the humanoid's sharpest return impact

Start from `eb756a08`. On course 1559 step eight the left foot delivered
4.684 N·s and the right 0.846 N·s during the 1 ms interval ending at
22.938 s. The combined normal impulse was 5.530 N·s. Including vertical
friction gave 5.529 N·s, and the independently inferred support from
whole-body momentum was 5.515 N·s. The old cushion first acted on this
course in step eight. Compare new and old motor commands from the same
incoming state with the same 1 ms actuator clock and native solver.

Require a lower worst 1 ms impulse on the matched strike and across the
original three courses (1559, 3167, 6863). Preserve the 20 ms improvement
over ordinary planting, sustained weight within 400 ms and mean placement
error below 1 mm. Record sliding, support interruptions and p95 tick cost.
Check the existing matched strikes and the raised, lowered and steady tread
controls. Test the final controller on a separate cohort (1061, 4231, 7753)
and report failures as well as successes. The visual replay must show the
instantaneous impact and its trailing 20 ms average on the same clock.

The first braking trial reduced the matched strike to 3.478 N·s. On the
three newly drawn courses its worst 1 ms push fell from 7.049 to 4.943 N·s,
but the 20 ms push rose from 21.657 to 22.239 N·s. On the earlier 5927
control, a very small correction split the load differently across two
ticks and raised the single-tick peak from 5.705 to 6.754 N·s. Investigate
that control using the existing planted leg stroke as a physical scale.
Reserve 1123, 4481 and 7907 for a second untouched test if the controller
changes, and retain the first three results.

The final opt-in motor adjustment uses the downward speed measured at
support loss, the current measured descent and the existing 1.25 mm
planting stroke. Ordinary planting and the native contact solver retain
their previous dynamics. The 5927 peaks returned to their shipping values.
The matched step-eight 1 ms peak fell from 5.530 to 3.478 N·s, the 20 ms
peak from 20.321 to 20.269 N·s, and loaded slide rose from 19.48 to
26.81 mm. Both walkers sustained weight after 46 ms. Direct ground
impulses including friction and an independent whole-body momentum check
confirmed the peak reduction. The instrumented walk preserved all 156,006
full-rate rows for the three paired courses after omitting diagnostics.

The two original three-course sets passed the declared targets. The two
unseen sets completed and reset all 48 steps but did not meet both
strict improvement tests. Course 1061 kept the 1 ms improvement and
20 ms regression described above. The last three courses reproduced
the shipping peaks. The raised, lowered and steady tread controls and
the two earlier matched strikes retained sustained support. Per-course
p95 varied with execution order. The next local work is to reduce the
20 ms push on 1061 without increasing the foot's loaded slide. Start by
matching the incoming state at that course's seventh landing.
[Reproduce the trials and watch the two controllers in gz-web-rs](measurements/local-manipulation/return-peak.md).

## 2026-12-14 — Humanoid return impacts after a loss of support

Start from `55a092b7`. Compare the planted walker with an optional motor
response to measured loss of foot load. Reproduce course 1373 step 6 and the
lowered tread step 8 from identical states through the first unloaded sample
after contact. Require a smaller worst 20 ms combined impulse at the return
and over the following observation window, with sustained weight by 400 ms.

Check full walks on known courses 1373, 3259 and 8087, and reserve 1559, 3167
and 6863 until the controller is fixed. On each cohort require all 24 steps
and resets, sustained support by 400 ms, mean forward error below 1 mm and
a lower worst combined 20 ms impulse within one second of touchdown. Measure
1 ms peaks, loaded slip, body momentum and p95 tick cost in both orders.
Repeat the raised, lowered and stationary tread controls.

The first prototype lifted the leg 2 mm after any loss of support. On the full
1373 walk the worst combined impulse rose from 20.377 to 21.291 N·s. A broader
descent-speed trigger also allowed a fall on historical course 5927. The
selected response uses the speed at the first loss of load and both feet’s
measured reactions. At the two matched landings, the first 20 ms after the
return fell from 19.203 to 13.778 N·s and from 21.288 to 18.602 N·s.
The peak 1 ms impact grew in both. [Matched strikes and recordings](measurements/local-manipulation/return-impact-probe.md)

The first whole-course readback caught a sampling problem on course 6863.
During step 2 the robot issued 19 tracking commands, all between two 50 ms
display samples. The recorder now exports the actual commands at 1 ms.
The verifier checks the count, peak, incoming position and every overlapping
display sample against this record. Both timing orders ran again with the
additional telemetry and the same frozen controller. All 832,032 original
physics records and 224 other files, including every replay, were identical.
The ten gz-web-rs recordings played and reset across 6,966 frames.

On the previous courses the worst combined 20 ms push fell from 20.377
to 19.604 N·s. On the three new courses it fell from 21.040 to 20.321 N·s.
All 24 new landings carried sustained weight by 63 ms. The mean placement
error was 0.418 mm in both lanes. The worst 1 ms impulse on unfamiliar
terrain rose from 3.587 to 5.530 N·s, and the number of reloads rose from
23 to 26. The mean of per-course p95 step costs fell by 23 and 173 µs in the two
orders on new terrain, and rose by 40 and 17 µs on the previous courses.
The next local phase will compare vector normal and friction
impulses at tread edges with the change in whole-body momentum.
[Course measurements and replay instructions](measurements/local-manipulation/return-impact.md)

Local checks passed 412 scene unit tests, 23 walking integration tests, 23
terrain recorder tests, six terrain landing probe tests, 18 matched probe
tests and 24 verifier tests. Focused LLVM coverage of the changed production
scene code was 89/89 lines and 133/135 regions. The full-course recorder
covered 169/170 changed executable lines and 261/266 regions. The four
matched probe sources covered 661/667 lines and 1,224/1,266 regions.
The verifier covered 453/456 changed lines and 783/793 regions. An independent
readback reproduced all displayed gauge positions on course 1373 and
reconstructed contact witness sliding from rigid-body motion on both matched
landings. [Reproduce the whole-course validation](measurements/local-manipulation/recontact-validation.md)

## 2026-12-13 — Stable local humanoid weight transfer

Start from main `4f9ecae4`. Keep the soft approach and use the measured
reaction on the landing foot to guide the motors as the foot accepts weight.
The previous courses (907, 2081, 5927) are available for development. Reserve
1373, 3259 and 8087 until the control law is fixed. Compare matched first
contacts, complete walks and terrain that rises, falls or stays in place.

Each three-course cohort must complete and reset, reduce recontacts before
sustained support and reduce either the number or duration of interruptions
over the full 400 ms. Require no increase in unresolved transfers at 400 ms,
mean forward miss below 1 mm and mean first 20 ms landing impulse within
10% of the softer gait or lower. Measure both feet, delayed strikes, motion
after first contact, refinement and p95 step cost in both execution orders.

We rejected a 600 ms handoff before running any reserved walks. When the
first tread rose, the second foot slid backward by more than 30 mm after
the 400 ms check. At 8.960 s the robot fell off the course. We added a
three-step native regression and measured both drift and further loss of
contact through one second. A 75 ms rise, a hold through 500 ms and a
gradual release through 750 ms survived all ten development conditions.
The preceding tick's upward reaction starts the transfer. Forward reach
then follows measured position while the support share follows the clock.
The test for a 2 kg sole spanning two decks checks the summed impulses
against the change in momentum plus gravity. A separate refined rebound
test detects load even when the foot has left the floor by the end of the tick.

* [The paired walks and load gauges](measurements/local-manipulation/planted-transfer.md) show sustained support on all 24 fresh steps. Reloads before sustained support fell from 24 to 18. Unloaded time fell from 480 to 266 ms in the first 400 ms and from 919 to 223 ms in the next 600 ms. Mean forward miss was 0.419 mm versus 0.409 mm. Mean impulse over the first 20 ms was 1.473 versus 1.449 N·s. These are pooled results. Some individual steps had longer interruptions or a harder landing.
* [Matched states through first impact](measurements/local-manipulation/planted-transfer-probe.md) isolate two right-foot landings. On course 4093 step 3, maximum foot displacement in 400 ms fell from 37.60 to 4.80 mm. The foot stayed loaded through the end of the step. On course 5927 step 5, the contact interruption fell from seven ticks to one.
* [Independent checks](measurements/local-manipulation/planted-transfer-validation.md) passed on the previous cohort too. Early reloads fell from 24 to 16, unresolved landings from five to zero and mean first 20 ms impulse from 1.711 to 1.609 N·s. Mean forward miss rose from 0.321 to 0.439 mm. Both execution orders reproduced all 96 non-timing files across the six courses. Verification also reproduced the 48 original tracked and soft comparison files on the three previous courses.
* On course 907, the new walk needed 755 refined ticks, down from 2,764. Its p95 step cost fell from 2.21 to 0.58 ms in both orders, close to the tracked gait before softer touchdown was added. Mean paired p95 fell by 1.01 and 1.09 ms on the previous courses and 0.54 and 0.46 ms on the new courses. The lowered-tread trial and two individual new courses show that the speed benefit varies.
* The largest combined 20 ms impulse on the unfamiliar courses rose from 17.54 to 20.38 N·s. The largest on the moving-tread trials rose from 17.86 to 21.31 N·s. Both were later strikes after a brief interruption. The next local task is to soften these impacts while retaining the new support.
* Ten gz-web-rs recordings played and reset. Checks covered 6,246 frames, 334,526 visual poses and shapes, and 2,411 load gauge samples. All 432 scene tests, 20 terrain recorder tests, 11 matched probe tests, 16 verifier tests, ten terrain-contact tests and the refined rebound test passed. Focused executable line and region coverage was 108/108 and 159/164 in the controller, 162/162 and 265/268 in the recorder and support sensor, 405/410 and 736/759 across the matched probe source, and 328/328 and 675/675 in the verifier changes.
* A second build over the synchronized RGBD integration at `1ddf459e` produced the identical terrain recorder executable. The two matched trials, course 1373 and the raised tread reproduced all 51 files excluding timing. The two changes touch disjoint files.

## 2026-12-13 — Softer local humanoid landings

The starting point is main `c5ad39b3`, including bounded compound contact attribution.
Compare the current tracked gait against a torque-controlled landing on the same terrain.
The matched trials use development course 73 and the previous high-impact landing on
course 1601. Compare both the first loaded millisecond and the first 20 ms, inspect
100 ms load transfer and the other foot, then recheck reset, stability and timing.
The three previously reported courses (529, 1601 and 4093) and three reserved courses
(907, 2081 and 5927) are separate cohorts. Before opening the reserved courses we
require a reduction in both pooled early impulses on each cohort, all walks completed
and reset, mean placement error below 1 mm and within 0.10 mm of its tracked baseline.

The control law was fixed before the reserved walks. It keeps the same angular
actuators, joint limits, horizontal correction cap and native contact refinement.
Development used seed 73 and earlier diagnostic courses 127, 701 and 2027.
The approach starts descending earlier and takes longer. A bounded horizontal
correction keeps the foot near its target during this longer descent. Full-rate
records retain both feet and each native deck reaction. The verifier also
checks late peaks and recontacts over 400 ms.

* [Run the two walkers and inspect the measured feet in gz-web-rs](measurements/local-manipulation/soft-touchdown.md). On the 24 fresh placements, the mean landing-foot impulse fell from 0.475 to 0.250 N·s at 1 ms and 3.729 to 1.711 N·s at 20 ms. Mean forward miss fell from 0.350 to 0.321 mm. On the 24 repeat placements, the corresponding 20 ms mean fell from 4.228 to 1.673 N·s and mean miss moved from 0.452 to 0.469 mm. All walks completed and repeated after reset. [Independent scorecard](measurements/local-manipulation/soft-touchdown-validation.md)
* From identical states at liftoff, the previously hard impact on course 1601 touched 151 ms earlier. Its first 20 ms carried 0.333 N·s. The largest 20 ms pulse in the first 100 ms came after recontact and carried 4.696 N·s, down from the baseline's 10.379 N·s. The standing foot carried more of the load. [Matched-state probe and replays](measurements/local-manipulation/soft-touchdown-probe.md)
* Raising the first tread by 6 mm, lowering it by 3 mm or leaving it steady yielded a smaller first 20 ms impulse in all three cases. The archived baseline replays matched the previous iteration byte for byte for the moving treads and the three repeat courses.
* On fresh terrain, reloads rose from 12 to 24 and five softened placements, versus three tracked placements, had yet to establish 30 ms of sustained support at the 400 ms cutoff. At the same time the largest 20 ms pulse in that window fell from 6.972 to 3.571 N·s. The next local iteration targets sustained weight transfer.
* Reversing run order reproduced all 48 fresh output files excluding wall-clock timing. Mean paired p95 step cost increased by 1.02 ms in one order and 0.87 ms in the other. Course 907 accounted for most of the increase as more than 5% of its ticks activated contact refinement. Ten gz-web-rs recordings played and reset, including matched states and the three changing-tread comparisons.
* All 429 scene tests passed. Focused production coverage was 61/61 lines and 101/102 regions for the controller, 224/226 lines and 393/411 regions for the terrain recorder, 287/290 lines and 537/561 regions for the matched probe, and 400/401 lines and 864/875 regions for the independent verifier. The stricter terrain recorder reproduced all 96 non-timing files for the fresh and moving courses.

## 2026-12-12 — Touchdown tracking on sensed steps

Started from main `574f78e2`. [Run the ten local phases and inspect the walks](measurements/local-manipulation/touchdown-tracking.md).

* Reproduced the three historical reversed landings with matched native states at liftoff. Separating height and horizontal position showed that the extra 52 ms airborne on course 127 step one let the foot travel back past its original touchdown. The final feedback reduced the three matched misses from 3.38, 15.32 and 7.91 mm to 0.65, 0.75 and 0.61 mm. [Matched swings](measurements/local-manipulation/landing-probe.md)
* The Rust Bevy walking controller now feeds measured horizontal foot position and velocity back to the hip, knee and ankle motor references on descent. It respects early recovery, limits the correction to 50 mm and stops correcting a loaded foot. Original SDF walks retain their behavior.
* Kept the control law fixed before evaluating seeds 529, 1601 and 4093. Across 24 reserved landings, mean absolute error fell from 6.653 to 0.452 mm, worst error from 12.148 to 2.918 mm. All six fresh walks crossed, supported both feet at the end and repeated after reset. On the three previously seen courses, mean error fell from 7.057 to 0.343 mm. The absolute mean horizontal approach speed fell while the first 20 ms carried more upward impulse. [Independent validation](measurements/local-manipulation/touchdown-validation.md)
* A second optional terrain reading observes the chosen sole footprint at the swing apex. Raising the first tread 6 mm or lowering it 3 mm while the leg was airborne changed its same-swing approach. The paired stationary runs matched every public sample. The range calculation preserves motor commands exactly when the only difference is sub-picometre ray arithmetic on an unchanged plane.
* The recorder retains every unloaded-to-loaded transition, the incoming native foot velocity, first interval and 20 ms impulses, reset and timing. A synchronized gz-web-rs replay retains native poses and overlays each target with its measured arrival. The independent checker reconstructs all landings, checks raw contact transitions and validates the held-out cohort separately from the diagnostic courses.
* All 423 scene tests passed. Changed scene production covered 220/222 executable lines and 307/319 regions. Recorder and verifier code covered 876/882 lines and 1,513/1,570 regions. Twelve final course and changed-tread replays played and reset in gz-web-rs. A reversed-order run reproduced all 24 fresh placements byte for byte. [Timing and contact measurements](measurements/local-manipulation/tracked-footholds.json)
* Next local physics work is reducing early landing load while keeping the gains in horizontal accuracy.

## 2026-12-12 — Sensed footholds on unseen steps

[Run both gaits and inspect the measurements](measurements/local-manipulation/sensed-footholds.md).
This source iteration starts from v1.2.0 and integrates concurrent Main
`a2f7c607`. The robot samples the live collision world through downward
range rays. It ranks reachable, level sole footprints and selects a forward
target and swing height at each step. Measurement, planning and actuation
use the Rust Bevy posture system and local f64 physics.

* Seed 73 was the development course. Its initial six-step test left the
  robot upright on the last elevated tread, so it did not prove descent.
  Eight steps give both gaits enough distance to reach and load the exit
  deck. The two intermediate treads now always have distinct heights.
* The walking policy was frozen before running seeds 127, 701 and 2027.
  Both gaits completed all 24 held-out steps and reproduced every sample
  after reset. Sensing changed 11 horizontal targets and selected lifts of
  52–60 mm. Physical touchdown moved in the chosen direction eight times
  and in the opposite direction three times. An additional paused-world
  test raised a tread by 6 mm and observed the change on the next step.
* The largest held-out increase in physical sole rise was 8.01 mm. The
  largest touchdown shift was 29.60 mm. Peak overlap stayed below 0.49 mm
  in sensed runs. Mean absolute touchdown error was 7.06 mm sensed and
  6.80 mm fixed. The next local phase should isolate swing and touchdown
  tracking before increasing terrain height.
* Independent checks recomputed all 24 decisions and 120 candidate scores
  from SDF and replay geometry. The range sensor covers immediate pose
  edits, finite endpoints, sensor and moving-body exclusion, and an origin
  on a vertical half-space. Regression tests also cover held commands,
  reset and recording failed walks. The course guide links the measured
  comparisons and gives the gz-web-rs playback commands. All six browser
  playbacks and resets passed, covering 3,126 recorded frames, 109,410
  shape and pose comparisons and 6,252 signed foot gaps.
* Focused optimized tests covered every changed sensor line and source
  region. Changed controller coverage was 193/194 lines and 323/336
  instantiated regions. Changed recorder coverage was 208/208 lines and
  336/352 source regions. All 9 recorder tests passed, including saving
  incomplete physical runs and rejecting invalid paired measurements.

## 2026-12-10 — Gazebo Rust 1.2.0 • terrain and recovery

[Run the six courses and read the measurements](measurements/local-manipulation/terrain-walk.md).
Started at v1.1.0, `57e9bc15`. Added finite oriented box queries, queued
force and torque prediction, local landing refinement and a configurable
static contact spring. The Bevy gait now accepts a level starting box and
a 3–7 s step period on the unchanged 1 ms actuator clock. The new Rust
`terrain_walk` command generates the SDF, telemetry, report and native
replay. The Linux package now builds 23 commands.

* The 7 s legacy level walk, result and archive were byte-identical.
  Its peak penetration was 4.286 mm. Reducing slop alone left over 4 mm
  in early trials. With 240 Hz fixed contacts, 0.1 mm slop, box decks
  and 3 s steps the largest overlap across all six courses was 0.541 mm.
  Mean level speed including the hold rose from 1.20 to 2.68 cm/s.
* All six 20 s runs reproduced 20,001 samples after reset. The first
  attempt diverged at 1 ms because scene reset restored the original
  integration settings. The recorder now rebinds those settings per epoch.
  A 0.075 friction pilot drifted 82 mm sideways. The 0.18 strip ended
  18.6 mm off line. With the lateral push, recovery reduced the miss from
  29.3 to 0.5 mm. The floor drop unloaded both feet for 18 ms.
* Independent replay geometry caught three shallow-edge errors up to
  44 µm. Clipping box features fixed all three. Rechecking the 4,812
  signed distances agreed within 2 × 10⁻¹⁴ m. Six WebGPU views and all
  2,406 recorded centers of mass were checked. The three isolated slide
  and grip cases stayed within 0.044 mm of the analytical trajectories.
* Focused release runs passed 6 terrain contact, 14 posture, 4 terrain
  recorder and 9 legacy walk tests. Additional failure cases cover
  malformed measurements, unavailable supports and interrupted exports.
  Changed executable lines and source regions were 63/63 and 82/85 for
  multifidelity, 111/111 and 204/211 for Rapier, 123/125 and 215/219 for
  scene, and 446/447 and 737/767 for CLI. The [data](measurements/local-manipulation/terrain-walk.json)
  includes the counts. The sequential benchmark measured p95 of 0.55–0.84 ms
  and p99 up to 2.28 ms per step on a shared host.
* The release evidence for this revision must include the staged workspace
  gate, per-crate line and region coverage, hosted CI, fresh Ubuntu install,
  installed browser and independent review. Publish only after those pass.
  The next local iteration should use sensed terrain for foothold and
  swing-height selection and test unannounced terrain beyond these fixtures.

## 2026-12-10 — Gazebo Rust 1.1.0 • articulated foot contact and walking

[Run both examples](measurements/local-manipulation/walking-robot.md). The ordinary Bevy step can now follow multiple rocking returns for an isolated ankle. The separate powered-robot policy refines an approaching foot with the full joint and contact solver, holding actuator inputs fixed. Both are opt-in.

An initial walking run exposed a 5.84% shortfall in reported ground impulse. Only the last native slice reached the public query. The corrected path publishes the summed scalar and signed vector and preserves the last slice’s load flag. An independent held-torque test checks the interval receipt. A two-tick approach estimate missed the first landing during the walking experiment.


The initial ankle damping produced rapid oscillations in swing. Reducing roll damping from 16 to 6 N·m·s/rad for this example and checking the solver’s linear tolerance brought the peak measured roll rate down to 2.41 rad/s. The controller moved the free-base humanoid 0.527 m in six alternating steps. All six touchdowns received four solves, with 428 refined ticks out of 44,000. The 50 ms landing impulse error against continuous four-way stepping fell from 0.585 to 0.385 N·s. Reset reproduced every recorded state. Sole penetration peaked at 4.29 mm. The walking evidence covers this slow level gait.

The isolated 200 ms command resolved five impacts for each of five directions and orientations. Maximum discrepancies against the independently integrated calculation were 1.36 × 10⁻¹² s and 2.81 × 10⁻¹² N·s. All 275 Rapier library tests, 166 earlier CLI tests and 16 new example tests passed in release mode. The 20 prior example outputs and powered sequence reproduced byte for byte. Clippy and formatting passed. Both examples played in gz-web-rs.

Focused LLVM coverage against `735a059f` measured 126/127 executable lines and 193/198 regions in gz-physics-multifidelity, 125/129 and 261/270 in gz-physics-rapier, and 471/475 and 835/877 in gz-sim-cli including the new examples. The release evidence records the separate whole-workspace checks, installation and publication status.

Next, compare load transfer on uneven ground and changing traction, including the effect of reducing contact penetration.

## 2026-12-10 — Return impact on the opposite edge

The opt-in `step_returning_ankle` follows the raised side back to the floor, solves the impulse across all four contacts and uses the remaining time to roll about the new edge. The ground reaction includes the strike once. Separate reports distinguish the instantaneous impulse from continuous loads. Ordinary robot stepping is unchanged. [Run the example and watch four gz-web-rs views](measurements/local-manipulation/returning-ankle.md).

In the original slide the raised side landed at 148.929 ms. The heel took 0.11642 N·s and the toe took 0.08757 N·s of normal impulse. The old supporting side received none and rose 0.343 mm by 200 ms. The foot lost 2.9903 mJ at the strike. All four mirrored and side views passed playback and reset checks over 804 WebGPU frames.

A closed-form angular momentum calculation checked an upright symmetric system in both directions at two speeds. For the pitched moving leg, a separate calculation projected momentum onto the two allowed motions after impact and independently integrated the smooth trajectory. Across 43 runs, 6,193 steps and 27 strikes, differences stayed below 4.70 × 10⁻¹³ s in timing, 1.34 × 10⁻¹² N·s in normal impulse and 1.57 × 10⁻¹² J in energy balance. Tests checked both sides of the predicted friction threshold and included a single 200 ms command spanning every transition, nanosecond splits, exact endpoints, five alternating returns across separate commands, pause, reset and rollback. All 273 backend tests and 166 tests across twenty CLI examples passed. All 940 previous trials reproduced byte for byte. Clippy and formatting passed.

LLVM covered 219/228 changed production lines and 464/484 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 342/347 and 640/653 in gz-sim-cli.

Next, track several returns within a single command. The new method accepts one return with both contacts fixed on either side of the impact. A second return, slip or an unsupported transfer rejects the whole command.

## 2026-12-09 — Rocking after the second corner stops

The opt-in `step_anchored_ankle` follows a sliding edge through two successive stops. Both ends can then hold while the foot rocks and the ankle bends. The solver shares the force along the edge as equally as the two friction limits allow. It keeps the impulses and energy lost during earlier sliding. The fixed contacts do no work. Ordinary robot stepping is unchanged. [Run the example and watch four gz-web-rs views](measurements/local-manipulation/anchored-ankle.md).

In the mirrored high-friction slides the heel stopped at 73.411 ms and the toe at 76.990 ms. The free side rose from 1.108 mm at 77 ms to 3.533 mm near 171 ms and descended to 3.341 mm by 200 ms. All four views passed playback and reset checks over 804 WebGPU frames. A separate test reached one corner's friction limit at 202.5 ms and verified rollback when both contacts could no longer hold through 203 ms.

An independent integration checked 47 trials and 5,887 steps, including 35 second stops. The largest errors were below 1.32 × 10⁻¹³ s in the second stop, 1.67 × 10⁻¹⁴ m in lift and 3.91 × 10⁻¹² N·s in tangential impulse. A symmetric case matched the compound pendulum equation. Review caught a rounding error when one contact carried almost no load. Computing its share directly made both orderings and both force directions agree. Tests covered nanosecond timing, reduced gravity, motion reversal, energy and momentum balance, coarse and split commands, pause, reset and rejection of a return strike. All 266 backend tests and 159 tests across nineteen CLI examples passed. All 893 earlier trials reproduced byte for byte. Clippy and formatting passed.

LLVM covered 203/206 changed production lines and 461/468 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 243/244 and 311/315 in gz-sim-cli.

Next, resolve the impact when the raised side returns to the floor and continue the remainder of that command. Simultaneous arrest from sliding, renewed slip and unloading of a supporting corner also remain outside this mode.

## 2026-12-09 — Turning around a gripping heel or toe

The opt-in `step_gripping_ankle` follows a sliding foot onto one edge and through the first corner coming to rest. It solves for the force needed to hold that corner, checks the available friction and continues the other corner's slide for the rest of the command. Ordinary robot stepping is unchanged. [Run the comparison and watch four gz-web-rs views](measurements/local-manipulation/gripping-ankle.md).

The heel gripped at 72.648758 ms. Between the first held sample at 73 ms and the end at 88 ms, the toe moved 1.236 mm. The heel used 43.9% of its friction limit at the end. Reversing the launch swapped the roles. All four views passed playback and reset checks over 708 WebGPU frames.

An independent nine-equation calculation checked 42 trials and 2,829 steps with 37 transfers onto an edge and 33 first grips. Maximum differences were below 1.19 × 10⁻¹³ s in grip time, 3.08 × 10⁻⁹ N in traction and 1.39 × 10⁻¹² N·s in tangential impulse. Tests covered all four corners, a 20 ms command containing both transitions, nanosecond splits, tiny residual slip, restarting with changed friction, momentum, work and rollback. All 261 backend tests and 151 tests across eighteen CLI examples passed. All 851 earlier trials reproduced byte for byte. Clippy and formatting passed.

LLVM covered 270/276 changed production lines and 611/625 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 352/357 and 621/647 in gz-sim-cli.

Next, let the other endpoint stop and check how both contacts share friction as the foot rolls about a stationary edge. For now, a second stop, renewed slip, endpoint unloading or another impact rejects the whole command without changing the state.

## 2026-12-08 — From flat sliding to a supporting edge

The new opt-in `step_tipping_ankle` continues a free ankle slide for the remainder of the same command when one side loses contact. Both loaded corners keep sliding. The solver integrates their forces, the hinge force and the work of friction across the transition without introducing an impact. The previous method still stops at the boundary for inspection. Ordinary robot stepping is unchanged. [Run the example and watch four gz-web-rs views](measurements/local-manipulation/tipping-ankle.md).

The original foot transferred its load at 43.093536 ms. At 64 ms the unloaded side had risen 68.300 µm. In the faster, higher-grip run it rose 616.258 µm. The gauges magnify the gap 325 times while the bodies stay at true scale. All four views passed playback and reset checks over 516 WebGPU frames.

An independent seven-equation calculation checked 32 trials and 1,885 steps, including 24 transitions. Maximum discrepancies were 1.63 × 10⁻¹³ s in transition time, 3.01 × 10⁻¹⁵ m in clearance and 4.21 × 10⁻⁹ N in normal force. Tests verified continuous velocity and acceleration at unloading, matching split and unsplit impulses, exact tick ownership, opening on all four edges and rollback on a return strike. All 256 backend tests and 144 tests across seventeen CLI examples passed. All 819 earlier trials reproduced byte for byte. Clippy and formatting passed.

LLVM covered 369/375 changed production lines and 795/815 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 551/555 and 993/1,036 in gz-sim-cli.

Next, locate the first corner that stops sliding and solve for grip there while the other endpoint continues to slide. A return strike and transfer onto a single corner also remain open.

## 2026-12-08 — Diagonal sliding with a freely turning ankle

The new opt-in `step_free_ankle_slide` lets the lower leg pitch and the sole turn about the vertical while each sliding corner develops its own friction force. The solver integrates ground and hinge impulses and stops at the first loss of flat support. It preserves the elapsed time even when the remaining interval is shorter than a nanosecond. Ordinary robot stepping is unchanged. [Run the example, inspect the equations and replay the four views](measurements/local-manipulation/free-ankle-slide.md).

After 200 ms at an initial 1.5 m/s the leg leaned 32.317° and the foot turned 15.149°. A hinge at the leg's mass center recovered straight translation. In two higher-grip runs the pressure reached an edge at 43.093536 and 61.930713 ms. At the first boundary one side carried zero load and the other carried 71.058 N. The last interval ends at that event, even on a 2 ms clock.

A closed-form launch calculation checked both angular accelerations. An independent integration in center-of-mass coordinates checked 8,291 intervals in 28 trials. Maximum discrepancies were 1.05 × 10⁻¹³ m in position, 9.73 × 10⁻¹¹ N in mean hinge force and 1.62 × 10⁻¹³ s in edge time. Four WebGPU views passed 391 browser frame checks and reset. The 246 backend tests and 136 tests across sixteen CLI examples passed. All 791 earlier trials reproduced byte for byte. Formatting and Clippy passed.

LLVM covered 407/414 changed production lines and 787/806 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 587/595 and 1,087/1,112 in gz-sim-cli.

Next, let the unloaded side lift and continue on the supporting edge for the rest of the interval. The current solver requires all corners to be sliding and cannot advance through sticking or tipping.

## 2026-12-08 — Forward and sideways braking together

A flat foot now slides diagonally under one Coulomb friction limit. The new `step_braked_ankle_plane` holds the ankle angle for one interval and reports the reaction force and brake torque. A free hinge at the lower leg's mass center can also slide diagonally without a brake. Ordinary robot stepping is unchanged. [Run the comparison and watch four gz-web-rs replays](measurements/local-manipulation/diagonal-ankle.md).

Starting at 0.60 m/s, doubling friction from 0.16 to 0.32 halved travel from 114.679 to 57.339 mm. All 3,150 steps in 40 trials agreed with independent calculations to within 2.93 × 10⁻¹⁶ m in position and 4.27 × 10⁻¹⁴ N in corner load. The foot stayed flat with four, three, two or one loaded corners. Eight cases beyond the support boundary returned errors with both links unchanged.

Long runs exposed false edge departures from rounding in the direction of travel. The pressure test now allows 10⁻¹² of the local half-width for roundoff. Stopping at the end of a tick also checks residual speed. All 48 endpoint tests passed at up to 10,000 steps, including times one nanosecond either side of the stop. The leaning-leg test checks the holding torque after braking. The four WebGPU recordings passed 1,004 frame checks and reset.

The optimized backend passed 237 tests and fifteen CLI examples passed 128. All 751 previous trials reproduced byte for byte. Clippy and formatting passed. LLVM covered 157/159 changed production lines and 322/326 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 533/542 and 786/815 in gz-sim-cli.

Next, let a free, offset ankle pitch during diagonal sliding and locate the first loss of flat support. Motion after diagonal tipping remains open.

## 2026-12-08 — Ten local phases from repeated rocking to a Bevy replay

The new opt-in `step_moving_ankle_sequence` advances a two-link ankle under one command, reports the ordered impacts and completes converging sticking rolls through rest. [Run both examples, review the equations and view seven gz-web-rs recordings](measurements/local-manipulation/settling-ankle.md).

| Phase | Delivered and checked | Visual evidence |
|---|---|---|
| 1. Repeated side returns | The pivot alternates. Each normal impulse is 0.892731 times the previous one in this fixture. | [Mirrored launches](measurements/local-manipulation/settling-ankle.jpg) |
| 2. Multiple strikes per step | A 200 ms step includes 12 explicit strikes and the remaining series. A strike on the right boundary is counted once. | [Event times](measurements/local-manipulation/settling-ankle-coarse.jpg) |
| 3. Finite settling time | Sum alternating arcs to rest at 2.511043 s. A step ending one nanosecond early still has motion. | [Height decay](measurements/local-manipulation/settling-ankle.jpg) |
| 4. Corner loads | The sum includes continuous support, explicit jumps and the final series. Each corner carries 19.62 N at rest. | [Corner comparison](measurements/local-manipulation/settling-ankle-coarse.jpg) |
| 5. Dissipation | Record work at every striking vertex. Sliding dissipates 322.278 mJ and the impacts account for the remaining 317.722 mJ. | [Energy decay](measurements/local-manipulation/settling-ankle.jpg) |
| 6. Ankle and ground force transfer | The mean ankle force includes the entire ground impulse. The integrated hinge load agrees across clocks to within 9.76 × 10⁻¹³ N·s over 2.4–2.6 s. | [Integrated loads](measurements/local-manipulation/settling-ankle-coarse.jpg) |
| 7. Powered landing and return | Preserve the 30 and 42 ms command changes. The 58 ms coast includes the 49.151 and 81.578 ms strikes. | [Powered replay](measurements/local-manipulation/settling-ankle-powered.jpg) |
| 8. Step-size independence | Refine the interval before an early return so two grids cannot accept the same single integration as evidence of convergence. Verified 2, 10, 50 and 200 ms clocks and a separate 3 s single step. | [Clock comparison](measurements/local-manipulation/settling-ankle-coarse.jpg) |
| 9. Restart | A second push at 2.8 s reverses travel and the foot settles again at 5.311043 s. | [Second launch](measurements/local-manipulation/settling-ankle-restart.jpg) |
| 10. Bevy playback and lifecycle | The lateral example runs on the physics schedule. Pause, reset and a missing floor clear stale reports. Seven WebGPU replays passed 2,087 frame checks and reset. | [Replay archive](measurements/local-manipulation/settling-ankle-replays.tar.gz) |

There were 25 lateral trials covering 11,620 steps, 1,196 explicit impacts and 22 settling events. Maximum time-to-rest error against independent quadrature was below 3.49 × 10⁻¹² s. Six powered trials matched the airborne reference. The optimized backend passed 231 tests and fourteen CLI examples passed 120. All 720 earlier trials passed. Nine examples reproduced byte for byte. Four changed numerically after the early-return correction, with identical event structure, maximum position component change below 3.37 × 10⁻¹⁴ m and normal impulse change below 5.53 × 10⁻¹² N·s.

Clippy and formatting passed. LLVM coverage on changed production lines and regions reached 249/258 and 441/456 in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity, and 793/809 and 1,278/1,338 in gz-sim-cli.

Next, solve diagonal sliding with a shared friction limit and check pressure across both sole axes. The current sequence step accepts up to 512 explicit impacts. Analytical settling requires unpowered, aligned sticking rolls. General pitch and roll together, twist and lateral takeoff are open. Ordinary robot stepping is unchanged.

## 2026-12-07 — Sideways sliding and load transfer

The opt-in ankle solver now follows pure sideways sliding, roll onto one side, grip and the return of the opposite side. An exact flat solution integrates the moving and stopped portions of a step separately. The edge solution accounts for the roll moment transmitted by the ankle. Tests check arrest one nanosecond either side of the step boundary, angular momentum about the new pivot, and rejection of a singular friction balance without changing either body.

With a starting speed of 0.40 m/s, slip fell from 50.968 mm to 29.052 mm at the tipping limit. The unloaded side stayed flat at that limit. Above it, slip stopped after 8.029 mm and the side rose 9.414 mm before landing at 328.126 ms with a 0.98831 N·s impulse. All 19,950 steps and 12 returns across 28 trials matched the independent calculation. All three gz-web-rs recordings passed 573 frame checks in total and reset correctly. [Measurements, equations and playback](measurements/local-manipulation/lateral-ankle.md)

The optimized backend passed 226 tests and thirteen impact examples passed 107, including Bevy pause and reset. All 692 earlier trials reproduced byte for byte. LLVM profiles covered 154/156 changed production lines and 246/249 regions in gz-physics-rapier and 644/654 lines and 1,142/1,174 regions in gz-sim-cli. Formatting and Clippy passed.

Next, follow repeated side returns through settling, including more than one impact per step. This lateral mode requires aligned, centered links and no drive. Mixed pitch and roll and complete sideways takeoff remain open. Ordinary robot stepping is unchanged.

## 2026-12-07 — Complete liftoff, powered flight and landing

The opt-in ankle step follows the last supporting edge until its force vanishes. It carries the motor command through flight, locates the next strike and resumes support in the remaining time. The report separates airborne time, impact, continuous loads and motor work. A closed-form regression checks launch with zero speed and acceleration, its time reversal, and a shallow return within a single tick. A release on a step boundary belongs to the next motor command.

All 24 mirrored trials matched an independent six-coordinate calculation across four public step sizes. After a 64 ms push the last load vanished at 67.091 ms. Turning the ankle in flight produced a 29.946 mm peak sampled clearance and an opposite-edge landing at 183.116 ms. Coasting produced a 0.111 mm clearance and a same-edge landing at 132.226 ms. The largest normal impulse difference across all 32 strikes was below 9.74 × 10⁻¹³ N·s. Both gz-web-rs replays passed 101 frame checks and reset. [Measurements, equations and playback](measurements/local-manipulation/airborne-ankle.md)

The optimized backend passed 222 tests and twelve impact examples passed 96, including Bevy pause and reset. All 668 earlier trials reproduced byte for byte. LLVM profiles covered 349/354 changed production lines and 658/678 regions in gz-physics-rapier and 436/442 lines and 816/837 regions in gz-sim-cli. Formatting and Clippy passed.

Next, extend sustained contact to sideways sliding and measure load transfer across the width of the foot. Powered flight currently assumes planar motion and zero bounce. The step accepts one complete release and one strike. Ordinary robot stepping is unchanged.

## 2026-12-07 — Sustained friction on a rocking foot

The opt-in moving ankle step now solves for friction and normal load together while the foot is flat or balanced on one edge. It locates stops and reversals within a step and reassesses heel and toe loads when friction changes direction. One regression catches a brief stop hidden between two positive speed samples. Another checks a heel that unloads exactly when sliding stops. Continuous friction, sliding distance and dissipated energy are reported separately from the landing impulse. The mean ankle force includes both.

The same motor commands produced 49.717 mm, 3.225 mm and 0 mm of sliding on three floors. The initial grip threshold from the shank moment balance was 0.263766. Across four step sizes, all 8,775 supported samples and 48 landings agreed with an independent six-coordinate calculation on grip or slip. The maximum difference in cumulative sliding distance was below 1.60 × 10⁻¹⁴ m. Both gz-web-rs replays passed 196 frame checks and reset. [Measurements, equations and playback](measurements/local-manipulation/friction-rocking.md)

The optimized backend passed 216 tests and eleven impact examples passed 90, including Bevy pause and reset. All 656 previous trials reproduced byte for byte. LLVM profiles covered 262/266 changed production lines and 467/490 regions in gz-physics-rapier and 520/533 lines and 887/914 regions in gz-sim-cli. Formatting and Clippy passed.

Next, follow complete liftoff through free motion and landing. Sustained friction currently covers forward and backward rocking on a horizontal floor with no bounce and at most one strike per step. Lateral slip and twisting remain open. Ordinary robot stepping is unchanged.

## 2026-12-07 — Repeated heel and toe returns

The opt-in planar support path now locates the instant a raised edge touches down and solves the impulse on the returning and planted edges together. It integrates load and motor work on both sides of the strike. A high-inertia test verifies the old edge can separate with zero impulse. Other checks cover a shallow approach, a return and immediate lift within one tick, arrival at the start and either side of the end boundary, and atomic rejection of a second return in the same public step.

Four alternating returns in each direction at four step sizes gave 32 impacts. All agreed with a separate analytical impulse solve and a finely integrated trajectory. The largest total impulse difference stayed below 1.17 × 10⁻¹³ N·s. The first heel return delivered 0.4930 N·s at the heel and 0.4083 N·s at the already planted toes. Both gz-web-rs views passed 161 frame checks and reset. [Measurements, equations and playback](measurements/local-manipulation/rocking-ankle.md)

The optimized backend passed 208 tests and ten impact examples passed 83, including Bevy pause and reset. All 648 previous trials reproduced byte for byte after sharing the standing and rocking fixtures. LLVM profiles covered 208/212 changed production lines and 331/343 regions in gz-physics-rapier and 530/538 lines and 878/908 regions in gz-sim-cli. Formatting and Clippy passed.

Next, extend sustained support and return to frictional sliding and grip. The current return path requires a frictionless horizontal floor, zero restitution and planar motion. It handles one strike per public step. Ordinary robot stepping is unchanged.

## 2026-12-06 — Standing and rocking after a landing

The opt-in moving ankle solver now follows a frictionless planar foot through a landing with no bounce, sustained load and lift onto either edge. It reports the strike separately from the support impulse and end forces. Conserving the shank's generalized momentum through impact removed a tiny false rotation that grew during a two-second standing test. A constant ankle torque acts only on advancing supported steps. The solver checks motor work against energy change before updating the bodies.

All 32 trials matched an independent calculation that keeps both links' coordinates and enforces the pin and ground constraints. The 8 kg assembly landed with a 14.40 N·s impulse and supported 78.48 N at rest. At 12 N·m the heel rose 21.08 mm. The opposite torque raised the toes by the same amount. Just below the initial tipping threshold, the heel unloaded between 62.75 and 63 ms and retained its partial impulse for that tick. Maximum link position error stayed below 6.65 × 10⁻¹³ m. Both gz-web-rs views passed all 61 frame checks and reset. [Measurements, equations and playback](measurements/local-manipulation/stance-ankle.md)

The optimized backend passed 201 tests and nine examples passed 77, including a Bevy pause and reset comparison against an uninterrupted run. All 616 previous trials reproduced byte for byte. Separate LLVM profiles covered 314/321 changed production lines and 713/738 regions in gz-physics-rapier and 559/564 lines and 938/968 regions in gz-sim-cli. Formatting and Clippy passed.

Next, lower the raised heel or toes and resolve the return impact and renewed support within one step. Sustained friction, lateral rocking and complete loss of support remain open. Ordinary robot stepping is unchanged.

## 2026-12-06 — Four corners of a flat foot land together

The opt-in moving ankle step now handles a whole box face striking a horizontal plane. It resolves the combined impulse and torque, then reports all four corners, including those carrying zero load. Where different normal loads produce the same motion, it chooses the nonnegative split with the smallest sum of squares. Tangential impulses obey a separate friction limit at each corner. Ordinary robot stepping is unchanged.

All 40 frictionless landings agreed with an independent calculation using both bodies and five hinge constraints. The largest corner impulse difference was below 2.71 × 10⁻¹³ N·s. With the ankle behind the heel, the heel took all 23.349 N·s and the toes rose at 2.27 m/s. Both gz-web-rs views passed all 23 frame checks and reset. [Measurements, equations and playback](measurements/local-manipulation/sole-ankle.md)

The optimized backend passed 193 tests and eight impact examples passed 69, including pause and reset through Bevy. All 576 earlier trials reproduced byte for byte. Backend tests check the analytical grip threshold, axis reversals, rotation from friction, second-impact rejection and invalid or unconverged solves. Separate LLVM profiles covered 234/239 changed production lines and 525/538 regions in gz-physics-rapier and 296/299 lines and 524/536 regions in gz-sim-cli. Formatting and Clippy passed.

Next, follow a fully inelastic landing into sustained support and check the weight transfer as the foot rocks onto an edge.

## 2026-12-06 — Both ends of a foot edge land together

Extended the opt-in moving ankle step to resolve two closing vertices on one edge at the same instant. Each endpoint reports its impulse, velocity and grip state. The combined report retains the normal impulse center and the full ground moment, including twisting friction. The step supports either end unloading and verifies the energy change before committing the jump.

All 36 frictionless runs matched the independent seven-constraint calculation. The maximum endpoint impulse error stayed below 2.36 × 10⁻¹⁴ N·s. Rotating the ankle axis shifted the load from 50/50 to 22/78 and then 0/100. Separate tests checked friction against a planar analytical solution, one end gripping while the other slides, reversal of the actual vertex order, energy gain rejection and recovery after a refused second strike. Both gz-web-rs views passed all 23 frames and reset. [Measurements, equations and playback](measurements/local-manipulation/edge-ankle.md)

The optimized backend passed 187 tests and seven impact examples passed 61, including Bevy pause and reset. All 540 previous trials reproduced byte for byte. Fresh LLVM profiles from the final sources covered 335/341 changed production lines and 688/702 regions in gz-physics-rapier, and 275/278 and 466/480 in gz-sim-cli. Formatting and Clippy passed.

Ordinary robot stepping is unchanged. Next, resolve a flat sole with four possible contacts and verify the net impulse and rotation even when individual corner loads are not unique.

## 2026-12-05 — Friction at a moving foot strike

Extended the opt-in Rust ankle step to solve the sideways and upward impulses together. The step reports toe slip before and after the strike, the friction impulse and whether the toe gripped at impact. Both the contact moment and the average load through the ankle include the sideways impulse. The solver rejects energy-creating jumps before changing either link. Free boxes and world-pinned feet retain their previous frictionless restriction.

All 36 cases matched a separate calculation using the two bodies' inertia tensors and a search over outgoing slip direction. At a friction coefficient of 0.22 the toe left the floor moving sideways at 2.652 m/s. At 0.75 it stopped slipping at impact and then rebounded. All four clocks agreed on either side of the predicted threshold of 0.5659834. The largest friction impulse error was below 1.46 × 10⁻¹⁴ N·s and energy balance error stayed below 1.38 × 10⁻¹² J. Both gz-web-rs recordings passed all 23 frame checks and reset. [Reproduction, measurements and playback](measurements/local-manipulation/frictional-ankle.md)

The optimized backend passed 178 tests and six impact examples passed 55, including Bevy pause and reset. The 504 earlier trials reproduced byte for byte. Separate LLVM profiles covered 133/137 changed production lines and 304/312 regions in gz-physics-rapier, and 444/451 and 763/800 in gz-sim-cli. Formatting and Clippy passed.

This covers a single corner strike. Next, resolve simultaneous contact at both ends of a foot edge and check the distribution of load before extending to full-sole support.

## 2026-12-05 — A foot transfers load to a moving lower leg

Added an opt-in step for a free lower leg and foot joined by a revolute ankle. The Rust solver follows both links through flight, a single frictionless corner impact and rebound. It reports the instantaneous reaction and the mean force through the ankle over the whole step. A rotating straight pair also reproduced the analytical continuous force for 100 steps without a strike. The Bevy example checks pause and reset.

All 32 strikes matched an independent six-equation calculation. The largest ankle impulse error was below 7.50 × 10⁻¹⁵ N·s. In 16 aligned steps the force error was below 3.13 × 10⁻¹¹ N. The heavier lower leg received a larger impulse but slowed less. The released ankle separated by 41.06 mm while both connected ankles remained aligned. Both gz-web-rs recordings passed all 23 frame checks and reset. [Equations, results and playback](measurements/local-manipulation/moving-ankle.md)

The optimized backend passed 171 tests and the five impact examples passed 48. All 472 previous comparisons reproduced byte for byte. Separate LLVM profiles covered 374/381 changed production lines and 774/802 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity and 623/629 and 1,049/1,091 in gz-sim-cli. Formatting and Clippy passed.

Ordinary robot stepping is unchanged. Next, add tangential friction at the moving foot and check when the toe sticks or slides.

## 2026-12-05 — A foot lands with its ankle pinned

Added an opt-in Rust step for a centered box on a world-fixed revolute ankle hitting a frictionless plane. It solves the swing, locates the first corner strike and returns the ground impulse, pivot impulse, bearing couple and joint speeds. Computing the signed rotation with atan2 fixed a lost turn near half a revolution in either direction. Tests cover the handoff to ordinary stepping, force and effort consumption, pause, reset and rejection of unsupported contacts before mutation.

All 32 pinned comparisons passed against an independent pendulum calculation. The largest corner error over 60 ms fell from 90.734 mm with ordinary stepping to below 1.33 × 10⁻¹³ m. Pinning the ankle raised the main trial's ground impulse from 3.39 to 7.03 N·s for the same incoming motion. The released ankle moved 60.61 mm during rebound. Both gz-web-rs replays were checked across 62 frames. [Equations, measurements and playback](measurements/local-manipulation/hinged-foot.md)

The optimized backend passed 162 tests and the four impact examples passed 40 tests. The previous 440 comparisons reproduced byte for byte. Separate LLVM profiles for the optimized example and test binaries covered 334/339 changed production lines and 593/610 regions in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity and 478/479 and 737/751 in gz-sim-cli. Formatting and Clippy passed.

The robot defaults remain unchanged. Next, let a moving lower leg carry the ankle and verify the transfer of momentum and reaction impulse between both links.

## 2026-12-04 — A tilted foot lands on a single corner

Added an opt-in Rust step for a free box against a fixed frictionless plane. It follows all eight corners, resolves the first impact using the world inertia and advances the remaining rotation. A rotating corner could initially miss a step boundary because the position check ignored angular uncertainty. Including the rotation tolerance fixed the endpoint sweep over 999 principal-axis spin rates. Regression tests check the exact boundary and one nanosecond on either side, a transient crossing between clear endpoints, energy loss, signed reactions and retry after refusing a second strike.

All 36 comparisons passed. The largest error in the striking corner's position dropped from 4.339 mm to below 7.39 × 10⁻¹⁴ m. In the toe case the corner rebounded while the center of mass was still falling. The independent reference uses a full inertia matrix and separate integration of Euler's equations. The earlier 336 vertical and 68 oblique sphere trials reproduced byte for byte. The ordinary robot path remains unchanged.

The optimized backend passed 154 tests. The tilted foot, oblique impact and vertical impact examples passed 10, 11 and eight tests respectively. Changed production line and region coverage respectively measured 322/329 and 533/549 in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity and 426/428 and 604/617 in gz-sim-cli. All 85 recorded frames across four gz-web-rs replays and four resets were checked. [Equations, error table and playback](measurements/local-manipulation/tilted-foot.md)

Next, constrain the foot with a revolute ankle and check how that changes the contact mass, hinge reaction and rebound. Frictional box impact and sustained multi-point support remain outside this opt-in step.

## 2026-12-04 — Friction, spin and angled landings

Extended the opt-in sphere and plane solver to apply Coulomb friction at the moving point of contact. It uses the sphere's inertia, advances spin and position through each bounce and ends sliding when the contact point stops slipping. The Rust example checks the Bevy clock, reset and reactions, and separately compares motion, rotation and energy against a solid-sphere reference. The robot defaults stay unchanged.

All 68 paired trials passed over 38,250 advancing steps per solver. Backspin delayed rolling from 194.68 to 276.23 ms. In the glancing bounce, the ordinary solve gave a 1.25 N·s friction impulse while the full-impact Coulomb law predicted 2 N·s. The new solve matched that prediction. The largest position difference against the reference over 300 ms fell from 112.09 mm to below 3.1 × 10⁻¹⁴ m. This measures agreement with the chosen law. Real ball and robot validation remain separate.

Tests cover existing support at the start of a step, end-of-step bounce rounding, changing spin axes, custom inertia, numerical limits and both signs of slip. The optimized backend passed 148 tests, the angled example passed 11 and the earlier vertical example passed eight. The 336 vertical comparisons reproduced byte for byte. Changed production line and region coverage respectively measured 127/128 and 220/221 in gz-physics-rapier and 433/435 and 643/654 in gz-sim-cli. The wrapper change was documentation only. Three gz-web-rs recordings cover all 453 samples and replay resets. [Equations, results and portable replays](measurements/local-manipulation/oblique-impact.md)

Next, isolate the first corner strike of a tilted box representing a free robot foot. Check the contact mass, impulse and outgoing motion before adding joints.

## 2026-12-04 — Resolve the instant a ball strikes the ground

Added an opt-in Rust solver for one nonspinning sphere and a fixed horizontal plane. It finds the collision within the Bevy step, integrates the rebound and reports equal and opposite impulses. It also handles repeated bounces and steady support. The ordinary robot solver is unchanged.

All 336 analytical comparisons placed the first impulse in the correct step. The ordinary solver missed that step in 60 cases. Maximum height error fell from 5.254 mm to below 10⁻¹⁵ m. In a separate repeated-bounce test, rounding at the end of a complete flight initially left the ball heading down. The corrected calculation passed at the boundary and one nanosecond to either side for elastic and inelastic returns.

The test for settling at 800 ms also caught a one-step delay in reporting steady support. After correcting for rounding, the flag changed at exactly 800 ms and stayed clear one nanosecond earlier.

The optimized backend suite passed 141 tests and the example passed eight, including a Bevy pause, impact, release, reset and replay. Changed production line and region coverage respectively measured 218/220 and 360/367 in gz-physics-rapier, 10/10 and 8/8 in gz-physics-multifidelity and 218/221 and 360/372 in gz-sim-cli. Both gz-web-rs recordings were checked at all 11 sample times. [Measured errors, recordings and reproduction steps](measurements/local-manipulation/plane-impact.md)

Next, test angled impacts with friction and spin against independent equations for sliding and rolling. Articulated feet remain on the ordinary solver.

## 2026-12-03 — Independent dynamics and contact checks, numerical step selection

Added the Rust `physics_foundations` example and tested the existing f64 Rapier dynamics against independent equations for accelerated translation and rotation, a coupled two-link arm at rest and in motion, free spin, impact, sustained support and sliding into rolling. The moving elbow acceleration was +5.401 rad/s² over 125 µs against +5.396 predicted. Dropping the velocity terms predicts the wrong direction. The sphere received the predicted 5 and 8 N·s impact impulses. Rebound height at 20 ms still lagged by 0.481 mm with a 0.25 ms step.

Added an opt-in grid estimator to the local rigid backend. It compares two warm trials after the Bevy actuator update. The selected grid advances the live world, and the report counts probe work and missed tolerances. For uniform acceleration, estimated and measured position errors agreed within 6 × 10⁻¹⁷ m. All six 8 mm landing walks repeated with identical motion and pressure through the shared 3.600 s prefix and first loaded the platform at 3.613 s. Tight step doubling reduced the peak center-of-mass difference to 0.849 mm against the fixed 64-step comparison but exceeded tolerance on 184 of 200 ticks and cost 37,336 solves. Fixed 16 used 3,200 and ended closer to the comparison. The walking defaults remain unchanged. [Equations, measurements, limitations and replay instructions](measurements/local-manipulation/physics-foundations.md)

Next, isolate the timing error with a single body hitting a plane between updates. Compare the first reaction time, impulse and rebound position against the exact trajectory as the impact shifts within a tick. Require convergence before using the result to guide robot contact resolution.

## 2026-12-03 — Humanoid crossing height and contact resolution

Added fractional millimeters to the Rust terrain example while retaining the integer format for existing runs. The installed pressure audit now checks 45 walks across nine heights at a fixed 1 ms controller interval. It records every reversal and scores the two adaptive policies against each continuous resolution and the subset where all three agree. At 5 mm, tick 3877 of the eight-step run exposed opposing vertical impulses at the edge. The audit now checks the net refined reaction separately from the upward contributions used to locate pressure. A regression covers cancellation and the single-step observation rule.

The original policy crossed through 5 mm and pressure guidance through 5.75 mm. At 6 mm the pressure-guided run fell 885 ms after the fourth placement. Continuous runs crossed at 3, 6 and 9 heights with four, eight and sixteen solves per millisecond. The four-step run fell at 5.25 mm and crossed again at 5.5 mm. These results rule out using a single crossing threshold as a correctness test. [Measurements, rerun commands and gz-web-rs recordings](measurements/local-manipulation/humanoid-crossing.md)

Next, start the 8 mm landing from the same incoming robot and contact state. Keep the controller clock fixed, compare the first change in impulse and motion with progressively shorter contact steps and check whether the result settles.

## 2026-12-02 — Pressure-guided contact refinement at two platform heights

Added an opt-in transfer policy driven by the measured normal load position under either foot. The Rust audit now compares the original, pressure-guided and continuously fine walks on the same inputs, including runs that fall. It restricts the first-stride comparison to the interval when all three are still standing. The original two-run audit remains available.

On the 5 mm platform the right-foot load error fell from 58.39 to 27.43 N and the forward recovery delay from 258 to 106 ms. On the 10 mm holdout all three fell. The pressure-guided policy missed the reference fall time by 26 ms versus 8 ms for the original. The next phase will bracket the crossing-to-fall transition with multiple platform heights and a finer reference. [Measurements and recordings](measurements/local-manipulation/humanoid-pressure-refinement.md)

## 2026-12-02 — Load under the humanoid feet at a platform edge

The optional pressure trace and gz-web-rs markers follow the normal impulses on each foot across every native solve, including contacts that release before the end of a public millisecond. The Rust audit reconstructs both pressure centers, compares floor and platform loads, and checks the four landings and final balance. The 1 ms body and contact histories with the sensor active matched the v0.1.4 package byte for byte.

Both 30 s runs recovered from the same sideways push. At 5.500 s the right foot carried 2.25 N on the platform with automatic transfer refinement and 123.14 N with continuous fine contact. Its pressure center in the adaptive run was 75.5 mm farther back. The next phase will test whether pressure-based refinement can reduce this difference. [Measured comparison and playback](measurements/local-manipulation/humanoid-foot-pressure.md)

## 2026-12-02 — Standby and wake after a light parcel placement

Both light parcels reached the shelf before the empty arm parked. When the shelf was removed after 250 parked solves, each parcel started falling on the very next solve; when the shelf remained, it supported the parcel through the scheduled wake. The adaptive and continuously dynamic parcel trajectories matched. The largest arm link-center difference was 2.08 µm on removal and 2.83 µm with the shelf retained. The previous comparator accepted a 0.5 m/s error in the first resumed parcel velocity. The new reference comparison checks the incoming state, link velocities and contact impulses, and the reset check exercises the same loaded world twice. [Run the comparison and watch the recordings](measurements/local-manipulation/light-arm-wake.md)

Next, measure the center of pressure under each foot of the balanced humanoid during a recovery step. The earlier course recorded total foot loads and sole geometry. Contact-point loads will show how the reaction moves across the sole as it transfers between the platform and floor.

## 2026-12-01 — Light parcel placement

The 100 and 200 g parcels reached the shelf in v0.1.2 but the force error was too small to lower the spindle far enough during the 18 s trial. Making the spindle respond to the fraction of weight still in the hand allowed the fingers to open at 9.770 and 10.381 s. Both parcels stayed supported. The 400 g run reproduced its earlier 9.798 s release. The required shelf load, speed limits and 30 ms dwell still apply.

At 200 g the gripper stayed closed both on a miss and when two adjoining surfaces together carried about 96% of the weight but the receiving shelf carried only 32%. The first correction still opened on a 100 g split load. A second support carried 0.023 N during the qualifying window, and in another trial it withdrew while the center of mass was still 1.8 mm beyond the edge. The controller now checks competing contacts and loaded geometry beneath the center of mass on each native solve throughout the window. Both light masses kept their grip on the shared, independently supported and withdrawing surfaces. The packaged shared-support world reproduces the split load. Next, exercise the light-payload placement through adaptive standby and wake, comparing the first resumed forces and motion with a continuously dynamic run. [Measurements and native replays](measurements/local-manipulation/light-shelf-placement.md)

## 2026-12-01 — Loaded arm and grip under acceleration

The two-finger gripper carried 100, 200 and 400 g parcels. At a measured 2.24 N per finger, the 200 g parcel held at steady speed and slipped 39 mm under upward acceleration. Raising the squeeze to 2.48 N held it. All 13 trials reproduced after reset, and a separate Rust tool checked the measured forces against the change in parcel momentum. Five 200 g recordings include the commanded release and the actual receiver landing.

The full jointed arm separately carried all three parcels over 462 mm. The shelf took the full 400 g load and the fingers opened. The 100 and 200 g cases retained some load in the fingers at 18 s. Reliable shelf release for those two masses is the next local phase. [Run the course](measurements/local-manipulation/loaded-arm-grip.md)

## 2026-12-01 — Wheeled robot turns and brakes on unknown traction

The robot reacted to sliding 94 ms after its first wheel reached ice. Its stopping distance differed from a continuous fine run by 9.03 mm and its resting heading by 0.45°. A later boundary delayed the brake, and dry ground produced no false trigger. Both wheel traces repeated after reset. The release includes a separate Rust checker for the journals, per-step timings and native recordings for gz-web-rs. Local loaded-arm qualification is next. [Measurements and runnable commands](measurements/local-manipulation/wheel-turn-stop.md)

The first local renderer run passed its robot tests but missed the server's production coverage threshold by one region. The follow-up exercises a live pair of differential drives when their owning world loses its identity, and checks pending odometry on removal. The next run cleared both numerical coverage profiles and found three valid native client records missing from the renderer index. The verifier now retains the original test records and indexes all clients after the last qualification run. The Linux package also installs the independent Rust checker alongside the simulator.

## 2026-12-01 — Published local physics MVP v0.1.0

The stable tag points to `d44ed242` on the Gazebo port. Both hosted release checks passed, with all 20 shipped crates above 95% on the required coverage metrics. The local suite passed 1,085 compatibility cases. Both physical graphics cards passed 92 cases, and two CPUs reproduced 15,454 robot states. [Stable release and coverage reports](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/physics-mvp-v0.1.0) · [Hosted release checks](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46542202377)

A fresh public download verified all seven assets and all 2,633 installed files. The packaged motor and gripper ran offline on Ubuntu 24.04. The gripper placed its parcel within 0.089 mm of the continuous fine run. The optional gz-web-rs recording shows a glancing collision and restart in 702 measured frames. [Public download and robot results](measurements/local-manipulation/physics-mvp-v0.1.0-public-download.json) · [Play the collision recording](https://github.com/gazebosim-rs/gz-sim-rs/blob/817bfbc5/docs/measurements/local-manipulation/gripper-impact.md)

A duplicate push job encountered a Linux process-table race in the native client test after the child exited. The release verification passed the same test. [Duplicate job](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46542191224/job/142283484520)

## 2026-11-30 — Restarting an impact and a loaded joint stop

Two grippers resumed during a glancing collision between their payloads. The peak normal impulses were 2.165 N·s in both arrangements, and the restored friction impulse matched the uninterrupted run through separation. Restoring a saved pair onto a controller with a pending effort or an active motor also preserved the receiving controller's commands when the import was refused. On a world-mounted rotor, a 0.05 N·m command against a mechanical stop produced the expected opposing impulse at the first resumed 2 ms step. Reversing the command released the rotor, and all 32 measured positions and speeds matched the uninterrupted run.

On a frictional box face, reversing the two colliders during native contact restoration preserved each body's own contact point and reversed the sign of the stored friction impulse. A separate box joined a second local world with a queued 16 N lateral force and 1.8 N·m yaw torque. Both available friction models reproduced the independent world's contact reaction and motion for 24 steps, including the first loaded solve.

A foot between two moving supports received measured vertical impulses of −0.886793 N·s from above and +0.342642 N·s from below. The tests also covered a finite support passing beside the foot, two contacts arriving together, and a rejected contact request followed by the correct response to a queued 80 N force.

The preceding complete CPU coverage run passed 3,808 ordinary tests and collected 1,338 profiles. The native solver covered 44,574 of 46,933 production regions, 13 short of the required minimum. Both physical GPUs passed 92 cases each and the exact package passed all 1,085 local native compatibility cases. [Package and physical measurements](https://github.com/gazebosim-rs/gz-sim-rs/blob/29547f01/docs/measurements/local-manipulation/physics-mvp-6f02041-local-robots.json) · [Watch the gripper restart](measurements/local-manipulation/two-loaded-grippers.md)

## 2026-11-30 — Final local contact and actuator checks

A torque command queued while two bodies were in contact preserved the saved poses and contact reaction. It changed the driven joint on the next solve, and the resumed robot agreed with an uninterrupted run. When two separately saved grippers would introduce a new payload collision, restoration rejected that combination and successfully loaded an earlier compatible save. A free box matched the predicted residual velocity under large opposing forces and the native speed limit in both horizontal axes. On a spring-driven slider the force reported at the start of each 100 µs step stayed within 0.02 N of the force measured from the following momentum change over 4,000 steps.

The preceding package on `07d87636` passed both offline Ubuntu installs, repeated 15,454 robot records on two CPUs and passed 92 cases on each physical GPU. The complete workspace and per-crate CPU and renderer coverage measurements determine stable release eligibility. [Installed and hardware qualification](https://github.com/gazebosim-rs/gz-sim-rs/blob/560dec9d/docs/measurements/local-manipulation/physics-mvp-07d8763-local-robots.json) · [Reproduce and watch the saved contact](measurements/local-manipulation/two-loaded-grippers.md)

## 2026-11-30 — Restoring local contact through impact and release

A gripper that releases its sphere can now be reunited with one that still holds its load. Both gripper orderings matched the uninterrupted solver through 700 steps and a later 2.165 N·s collision between their payloads. The restored oblique hinge hit with 0.161477 N·s and returned to contact six milliseconds after re-placement. The moving-deck and driven-hinge tests also check that stale time, incompatible geometry and a queued torque have the correct effect on the next solve. All of these scenarios use the local Rust solver. [Watch the two loaded grippers and reproduce the comparison](measurements/local-manipulation/two-loaded-grippers.md)

## 2026-11-30 — Resuming a loaded robot locally

Restoring two loaded grippers used to panic on the first physics step. The repair preserves each gripper’s contact rows in its own native island. Both grippers now match the uninterrupted simulation on all four first finger impulses and on the following 200 steps through release. A separate loaded rotor ran through drive reversal and braking twice from a saved mid-drive state, matching angular motion and measured applied torque for 200 steps each time.

The CPU qualification now enables the public XPBD moving-support checkpoint feature. The local viewer also no longer builds the unreachable live-worker recovery loop. Its socket still accepts the original operator URL, advances the robot exactly once and refuses a stale retry. The public parked-controller interface still reports a robot’s actual joint scene and clock and accepts the single matching request. The command, public ID restoration and viewer checks passed along with 500 release-verifier tests. The stable tag awaits complete coverage on the final source. [Review the local solver](https://github.com/gazebosim-rs/gz-sim-rs/pull/2)

## 2026-11-30 — Building the local release candidate

The local source retains all upstream port crates, the XPBD solver and the GPU backend. The standalone walking tests retain their ground-contact and native-state comparisons. All five humanoid regressions passed and every Cargo target compiled with all features. The tests’ checkpoint feature also affects the two installed scene examples. Their dependency report includes `bincode` and `serde_arrays`. The Rust packager now copies bincode’s original `LICENSE.md` and verifies the accompanying texts against the actual Cargo inputs. The main simulator and control tools retain their runtime dependencies. [Notice file hashes](measurements/local-manipulation/local-split-notices.json)

### Free linkage and payload impact, 2026-11-30

A 0.4 kg sphere struck the tip of a freely moving three-link mechanism. The local solver saved both bodies in contact at 86 ms and resumed a normal impulse of 0.127930 N·s on the next step. Joint and body motion and each link's normal, tangential and warm-start impulses matched the uninterrupted run for 180 steps. The impulse also agreed with the sphere's momentum change in all three axes. After withdrawal a second restore reproduced separation. Changing the sphere's mass rejected the incompatible image and the destination then accepted its matching image.

Run `cargo test --locked -p gz-physics-multifidelity --features partition-checkpoint --test floating_payload_checkpoint -- --nocapture`. Against the 1,325-input headless source report the tests reached 84 previously uncovered Rapier lines and 13 multi-fidelity lines.

## 2026-11-30 — Preserving the runnable local package

The package sources include the Rust installer checks, the upstream motor and pendulum worlds, controller journals and the recorded robot courses. Using the installation recipe from the full candidate reproduced all 997 static package files byte for byte, including the readme, worlds and gz-web-rs recordings. A fresh binary build and all release checks are still required on the proposed local source. [Run the candidate](LOCAL_CPU_MVP.md) · [Packaging measurement](measurements/local-manipulation/local-split-package-data.json) · [Full development history and previous measurements](https://github.com/gazebosim-rs/gz-sim-rs/blob/3d8c0fe2/docs/MULTIFIDELITY_WORKLOG.md)

### Grounded and timed linkage reload, 2026-11-30

A three-link mechanism landed while sliding. A local restore retained its warm support impulses and a queued 3 N·m effort. The first resumed normal impulse was 0.219296 N·s, differing by 0.008338 N·s from the identical state without the command. All three link reactions and the mechanism's motion matched the uninterrupted run. A checkpoint built with a different floor height was rejected, and the destination could still load the matching image.

The contact-free floating mechanism resumed its recorded 375 µs solver interval, rejected a 1 ns duration mismatch and later restored a fixed 1 ms checkpoint. The pending torque survived each restore and was consumed by the next advancing step. These tests reached 24 previously uncovered multi-fidelity source lines across six public methods and one additional Rapier line in the 1,325-input comparison. Run `cargo test --locked -p gz-physics-multifidelity --features partition-checkpoint --test articulated_tree_resume -- --nocapture`.

### Local port inventory review, 2026-11-30

The 25ce7660 candidate passed 1,085 of the 1,087 inherited integration checks. Two distributed-adapter tests had been misclassified as local, and the original comparison correctly reported them missing. The private local verifier now binds those two to their original Rust definitions and their passing full-integration results on 6a08b9c6. The prospective local gate requires every other name, all discovered tests and the original native, GPU and production coverage checks. The physical RTX 5090 separately passed offscreen rendering and server placement. [Ownership and evidence](../planning/local-port-baseline/ownership.json)

### Resuming a driven local rotor, 2026-11-30

The local motor example resets the joint and PID to their initial state. A new local backend test instead saves the native solver state after 160 ms under speed feedback, reverses the command, and then brakes. Across two restores, all 200 samples per replay match the uninterrupted run exactly for measured applied torque, joint angle, joint speed and body motion. A second test checks that a corrupted image or incompatible joint limit leaves a running rotor intact. Both use the published multi-fidelity backend. The test actuator recomputes torque from shaft speed each tick and has no controller history to serialize.

The two tests exercised 295 of 334 LLVM regions and 169 of 181 lines in the native rotor checkpoint implementation. Run them with `cargo test --locked -p gz-physics-multifidelity --features partition-checkpoint --test articulation_checkpoint driven_rotor::`.

### Fingertip motion and flat-foot contact admission, 2026-11-30

A freely translating two-link hand matched the predicted centers of both fingers within 1e-12 m. Applying torque invalidated that prediction before the solve. A spinning finger followed its predicted arc and stopped at the native hinge limit. Separate checks exercised both coupled contacts at a joint stop and equal, opposite impulses on independently mounted fingers.

On a sliding pad a 2 kg articulated foot carried 0.03924 N·s over 2 ms without changing tangential speed. Moving the foot beyond the pad removed the load, tilting transferred support to an edge, and a rough pad slowed the foot. While the ground carried the foot, the independent point-impulse solver declined the contact. After removing the pad, its 0.08 N·s impulse matched the change in total momentum. Run `cargo test --locked -p gz-physics-multifidelity --features landing-audit --test contact_admission`.

The same contact suite now checks four conservative handoffs. A fingertip rolls back a trial that crosses a surface, advances to the actual contact time, and stops after the expected 1 N·s material impulse. Under gravity a vertical hinge stays put while the equivalent horizontal hinge swings. A spinning deck, an external lift and a grounded articulated foot all use the ordinary native solve where required. A controller that retains a removed deck ID cannot inadvertently advance time.

## 2026-12-05 — PR 3 native and renderer test timing

The native retirement test passed 50 consecutive runs against `fa52e580` with the PR applied. All three process cleanup tests passed together. The remaining [hosted failure](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46646348873/job/142638514419) happened in the separate renderer device-loss test.

Holding the previous frame open reproduced that assertion. The test now checks that the pending frame returns Waiting before Bevy can run the injected failure, restores the real completion signal and waits up to five seconds for the GPU. The next update must still report the exact device-loss reason. All 26 renderer library tests passed under software Vulkan, followed by 20 consecutive passes of the corrected case. Rust formatting and renderer Clippy passed. Neither change affects production code.
