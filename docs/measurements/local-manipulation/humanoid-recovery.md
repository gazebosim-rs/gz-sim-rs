# Recovering from a sideways push on a raised platform

The 30-axis humanoid fell **backward** at 7.686 s in the ordinary 1 ms run after an 80 ms, −60 N sideways shove. Its right foot rolled off the platform onto the floor, forward motion failed to resume, and the center of mass moved behind both heels. With the new `--auto-transfer` option, the robot started moving forward at 5.409 s, completed all four placements and stood on both feet for the final 2.489 s. The two runs used the same SDF and produced identical public observations through 3.412 s, when the policy first selected finer contact. [First-stride measurements](humanoid-recovery-timeline.md) · [Play the comparison in gz-web-rs](humanoid-recovery-view.md)

## When the walk uses finer contact

The Rust example evaluates the last completed 1 ms sample before advancing the simulation. During single support, it projects lateral body motion using the gait’s inverted-pendulum estimate. It requests finer contact when the swing foot is more than 3 mm higher than the stance foot, the stance impulse exceeds 0.1 N·s, the swing impulse is below 0.001 N·s, and the projected center of mass has moved more than halfway from the stance-foot center to its inner edge while the body is moving toward the swing foot. Each foot’s load includes the floor and the raised surface. The policy uses the measured motion and support loads throughout the walk.

Ordinary contact resumes after the projection has stayed between the foot centers and both feet have carried more than 10% of the combined load and over 0.001 N·s for 50 consecutive public observations. A fall ends the current refinement interval. The controller and input journal advance once per millisecond throughout. In this trial the −60 N push triggered 0.25 ms contact between 3.412–3.794 s and a later weight transfer triggered it again between 23.857–25.825 s. That used 37,050 native solves, compared with 120,000 for continuous 0.25 ms contact. [Run the installed example](../../LOCAL_CPU_PACKAGE.md#walk-the-humanoid-over-a-5-mm-rise)

## Does the first impact decide the walk?

Starting at force removal, refining the same 280 ms interval (3.460–3.740 s) produced a completed crossing at all four tested resolutions, from two to sixteen native solves per public tick. Shorter windows changed outcome with resolution. At four solves, two runs with identical histories through 3.569 s landed at the same time, 3.577 s. Giving one of them a further 20 ms of refinement changed the first upward impulse from 0.1220 to 0.1288 N·s. That run regained forward motion and crossed. The other moved behind its heels and fell at 7.103 s. At two and sixteen solves per tick the shorter window crossed and the longer one fell. This limits what one landing or one successful resolution can establish about physical accuracy. [Matched-state timeline](humanoid-recovery-timeline.md) · [Fixed-window trials](humanoid-recovery-windows.md)

## Disturbance checks

Every trial ran for 30 s on the 5 mm rise. A crossing required four placements, both rear soles beyond the leading edge, a final stable stand and no recorded fall. Negative pushes point toward the airborne foot. For the seven measured forces, the automatic result agreed with continuous 0.25 ms contact on whether the robot crossed. The −260 N case illustrates the remaining sensitivity to step size. [Outcome data and trace checksums](humanoid-recovery-trials.json) · [Earlier reference trials](humanoid-push-envelope.md)

| Chest push | Ordinary 1 ms | Continuous 0.5 ms | Continuous 0.25 ms | Automatic, up to 0.25 ms | Refined public ticks of 30,000 |
|---:|---|---|---|---|---:|
| −500 N | Fell 4.776 s | Fell 4.780 s | Fell 4.776 s | Fell 4.779 s | 1,395 |
| −260 N | Crossed | Fell 12.193 s | Fell 6.606 s | Fell 6.565 s | 322 |
| −120 N | Crossed | Crossed | Crossed | Crossed | 311 |
| −60 N | Fell 7.686 s | Crossed | Crossed | Crossed | 2,350 |
| −30 N | Crossed | Crossed | Crossed | Crossed | 2,214 |
| 0 N | Crossed | Crossed | Crossed | Crossed | 822 |
| +60 N | Crossed | Crossed | Crossed | Crossed | 1,283 |

With the same automatic selector at −60 N, four, eight and sixteen native contact solves per refined tick completed the crossing. Two solves fell at 7.017 s even though the continuously fine two-solve run crossed. This is a tested setting for the upright walking course. The sixteen-solve trial also exercised the 4,096-frame archive limit. The recorder now reserves space for the whole walk, both push boundaries, first platform loads and the first fall. All 4,090 retained frames in that run matched their 1 ms physical observations through 30 s. The full physics trace still contains every millisecond.

## Cost over the first eight simulated seconds

Each mode of the release binary at `5e466d0` ran three times with one worker pinned to logical CPU 2 on the Ryzen 9 9950X3D, rotating the three lane orders. The duration includes choosing contact resolution and advancing the public step. Trace serialization and recording frames take place outside that timer. The table gives medians of three process measurements. Each lane’s three public traces matched byte for byte. The 8 s horizon covers the first transfer and the ordinary fall. [Nine timing trials and changed-code coverage](humanoid-recovery-trials.json)

| Contact mode | Native solves in 8 s | p95 public step | p99 public step | Total measured stepping time |
|---|---:|---:|---:|---:|
| Ordinary | 8,000 | 0.618 ms | 1.007 ms | 4.686 s |
| Automatic transfer | 9,146 | 1.126 ms | 2.406 ms | 5.529 s |
| Continuous fine | 32,000 | 2.656 ms | 3.358 ms | 18.808 s |

To repeat a timing trial from the extracted Linux preview, run each command with a fresh output directory and substitute an allowed CPU on your machine. Read `all.p95_ns` in the generated `timings.json`. Use the default 30,000 ticks for the crossing verdict.

```sh
taskset -c 2 ./bin/humanoid_terrain cost-ordinary --continuous --push-n=-60 --ticks 8000 --timings
taskset -c 2 ./bin/humanoid_terrain cost-transfer --continuous --push-n=-60 --ticks 8000 --timings --auto-transfer --reference-substeps 4
taskset -c 2 ./bin/humanoid_terrain cost-fine --continuous --push-n=-60 --ticks 8000 --timings --reference-substeps 4
```

## Verification

All 25 humanoid example tests passed. One and eight worker threads reproduced the −60 N result, contact schedule, complete public trace and both replay files byte for byte. Ordinary stepping, automatic touchdown and manual interval selection reproduced the previous binary’s outputs through the first 3.85 s. Instrumented unit tests and native walks covered all 61 changed executable lines and all 114 mapped regions in the shipped example.

The Linux preview built from clean upstream revision `3fadea6914306085c080d8df56b9d2ab40066493`. An unprivileged, read-only Ubuntu 24.04 container with networking disabled verified the installed checksums and repeated the ordinary, four-solve and sixteen-solve trials. The installed ordinary and four-solve recordings matched the packaged recordings byte for byte. The sixteen-solve output reproduced the 4,090-frame native recording and complete public trace. Chromium played and rewound both packaged walks, checking all 3,800 displayed frames and 125,400 body poses and shapes. [Package checksum, trace hashes and frame counts](humanoid-recovery-trials.json)
