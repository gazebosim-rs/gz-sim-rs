<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Taking weight after a soft landing

Both humanoids sense the terrain, choose where to land, and lower the foot gently.
The new controller uses the first measured ground reaction to change how the
motors transfer weight onto that leg. It is an option on the local Rust Bevy
walker. The native rigid-body solver still determines the motion of both feet.

![Paired gz-web-rs frames and all 24 first-contact histories on three new courses](planted-transfer-courses.jpg)

## Run and watch

Use a fresh directory for each recording. Start the replay server on a free port.

```sh
export RUSTC_WRAPPER=
cargo run --release --locked -p gz-sim-cli --example terrain_walk -- \
  transfer-walk --planted-transfer --unseen-seed 1373 --benchmark
cargo run --release --locked -p gz-sim-cli --bin gz-sim-rs -- \
  transfer-walk/seed-1373/comparison-replay --server --replay --web-viewer 9002
```

Open the viewer and press Play. The synchronized view offsets the two native
robots sideways so they can walk the same course. **Orange** uses the previous
soft landing. **Teal** uses the new weight transfer.
[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) ·
[Open the replay in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

The yellow line shows the chosen forward position. A white dot marks the
foot's measured forward position at first load. Beside each landing a colored
bead moves up a 30 cm post. Its height shows the new foot's share of both
feet's total upward normal impulse during the 20 ms ending at that frame.
The white line halfway up the post means equal load. A bead at the bottom
means no upward impulse on the new foot. The post retires at the next step.
Positions and gauges are displayed every 50 ms. The two separate recordings
keep their original poses and the load records include every millisecond.

Replace the seed option with `--tread-change raise`, `lower` or `steady`
to remeasure a tread while the foot is airborne. Serve the output directory's
`comparison-replay` directly for these trials. In both modes, `softened` and
`planted` contain the individual SDF worlds, replays and measurements.

## Controller and observations

Use `planted_transfer="true"` with `sense_terrain="true"`,
`track_touchdown="true"` and `soft_touchdown="true"` on the walking program.
Each actuator interval lasts 1 ms. The preceding public interval includes
all native substeps. For each fixed body, the load reading takes the positive
world Z component of its net normal impulse on the foot. This excludes friction
and reactions from moving bodies. The finite treads in these trials are fixed
bodies whose poses can be edited between solves.

The controller starts its clock when the measured impulse exceeds 0.001 N·s
following an airborne approach. At the next solve a half-cosine ramp begins.
It reaches full strength at 75 ms, stays there until 500 ms and fades to zero
at 750 ms. A gap in support leaves the clock running. A recovery step takes
priority. Pausing freezes the clock and resetting clears the transfer.

At full strength the landing leg gets at least 22% of the two legs' commanded
support, with the other leg taking the remainder. The motor targets extend
the landing leg by 1.25 mm. The forward reach correction is five times the
projected error from the chosen position, scaled by the ramp. One quarter of
the final airborne correction fades out over the first 20 ms. The combined
correction is limited to 16 mm and fades out with the transfer. These are
gains tuned for this 75 kg robot. They affect joint torques. Ground load and
foot slip are outputs of the contact solve, and the commanded fraction can
differ from the measured fraction.

On the first contact the previous and new controllers have the same inputs.
The first change to the motor commands takes effect on the following tick.
Subsequent steps can have different incoming states. To isolate the effect on
an individual landing, the [matched-state experiment](planted-transfer-probe.md) runs both robots identically
up to and including that strike.

The independent verifier checks every deck reaction and the command's preceding
measurement. It follows contact interruptions and horizontal drift for 400 ms,
then checks for later unloading through one second. A separate test compares
the integrated impulse on a two-deck foot with its change of momentum plus
gravity. [Definitions and acceptance criteria](planted-transfer-validation.md)

## What changed on unfamiliar steps

We set the motor gains and comparison criteria before walking courses 1373,
3259 and 8087. All 24 planted steps achieved 30 ms at or above 10% of body
weight within 400 ms, up from 22. The landing foot spent a combined 489 ms
unloaded in the first second of these steps, down from 1,399 ms. Neither
gait had a tick with both feet unloaded in those intervals.

The largest **combined** push over 20 ms rose from 17.54 to 20.38 N·s.
Standing still would give 14.715 N·s. On step 6 of course 1373 the new foot
first touched at 16.928 s, unloaded for 30 ms and returned to one tread.
At +44 ms it began bearing on a second tread too. The heaviest window
(+38 to +57 ms) delivered 9.402 N·s to the left foot and 10.975 N·s to
the right. The measured increase in upward body speed was 0.0754 m/s.
Subtracting gravity's impulse from the combined push and dividing by 75 kg
predicts 0.0755 m/s. This extra upward motion is a cost of the faster weight
transfer. The largest forward or backward displacement after 400 ms also
rose from 19.60 to 21.41 mm, even though the mean displacement decreased.

## When the ground height changes

We changed the first tread at 1,200 ms and measured it again at 1,458 ms.
Both walks had identical first contact times, positions and impulses. The
table compares the previous and new gaits on that first landing.

| Tread change | First touch (ms) | First 20 ms impulse (N·s) | Start of 30 ms of sustained load after touch (ms) |
|---|---:|---:|---:|
| Rise 6 mm | 2,062 | 0.574 → 0.724 | 91 → 27 |
| Drop 3 mm | 2,045 | 2.102 → 0.227 | 90 → 27 |
| None | 2,056 | 0.026 → 0.510 | 88 → 16 |

All six runs completed eight steps and reproduced after reset. Across the
24 placements the new gait shortened the total unloaded time in the first
second from 1,653 to 661 ms. The largest combined 20 ms push rose from
17.86 to 21.31 N·s, on step 8 of the lowered course. That step also took
2,402 refined ticks, up from 19. The new gait still lets the second foot
on the raised course move back 17.40 mm, compared with 10.65 mm in the
previous gait. An earlier version released the command sooner, let the
foot slide back over 30 mm and fell on the next step.

## What each step costs

Each walk takes 26,000 public steps. The table reports wall time at the
95th percentile over a walk in milliseconds. For each previous course we
ran the tracked and softened pair, then the softened and planted pair on
the same CPU core. We repeated both in reverse order. The tracked column
uses the outer runs. The other two columns use the inner pair.

| Course | Tracked p95, forward / reverse | Softened p95, forward / reverse | Planted p95, forward / reverse | Refined ticks, soft → planted |
|---|---:|---:|---:|---:|
| 907 | 0.578 / 0.580 | 2.207 / 2.210 | 0.582 / 0.582 | 2,764 → 755 |
| 2081 | 2.213 / 2.235 | 2.229 / 2.223 | 0.833 / 0.588 | 3,275 → 788 |
| 5927 | 2.210 / 2.204 | 2.211 / 2.211 | 2.208 / 2.205 | 3,565 → 2,912 |

On 907 and 2081 the fraction of ticks using four native solves dropped below
5%. On 5927 it stayed above 5%. On the unfamiliar courses the mean paired p95
fell by 0.54 and 0.46 ms in the two orders, mostly on course 1373. Timings
vary with the host and the distribution of these expensive ticks. All six
pairs produced identical motion and load files in both orders.
