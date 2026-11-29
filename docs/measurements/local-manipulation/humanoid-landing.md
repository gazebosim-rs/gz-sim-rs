# What changes during a humanoid landing?

The 30-axis walking robot takes extra contact steps as an airborne foot approaches either the floor or the finite 5 mm platform. The controller still runs once per millisecond. After a 120 N sideways push the robot crossed the platform and recovered. After a 60 N push it fell at 6.822 seconds. A finer clock for the entire walk recovered from both pushes. The impact interval accounts for part of the first-force difference. The motion leading up to impact also matters.

![Two gz-web-rs captures at 8.8 seconds showing the robot upright and fallen](humanoid-landing.jpg)

[Watch the 120 N recovery](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11582%2F) · [Watch the 60 N fall](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11583%2F) · [Download both recordings, traces sampled at each displayed frame, and measurement receipts](humanoid-landing.tar.xz)

## Separate the incoming motion from the impact

The same loaded SDF, command journal, native solver and 1 ms contact steps produce the incoming state on every fixed-window lane. A Rust checker requires byte-identical millisecond observations through tick 3,462 for the 120 N push and tick 3,569 for the 60 N push. Only the next 20 ms use the finer contact clock. Each impact measurement sums the right foot’s upward impulses on both surfaces. First impact is the first public millisecond above 0.001 N·s after the push starts with the right foot unloaded. The next column includes that millisecond and the following nine. An independent time-aligned integration and the center-of-mass errors are in the included JSON receipts.

| Contact step during landing | 120 N first / first ten ms (N·s) | 60 N first / first ten ms (N·s) |
| --- | ---: | ---: |
| 1 ms | 0.508 / 15.078 | 0.098 / 1.189 |
| 0.5 ms | 0.821 / 15.287 | 0.116 / 1.268 |
| 0.25 ms | 0.975 / 15.367 | 0.115 / 0.521 |
| 0.125 ms | 1.129 / 15.517 | 0.117 / 0.410 |
| 0.0625 ms | 1.621 / 15.606 | 0.114 / 0.398 |
| Automatic 0.25 ms near touchdown | 1.003 / 15.371 | 0.114 / 0.519 |
| Continuous 0.25 ms from world load | 3.453 / 15.762 | 0.131 / 1.080 |

In the 120 N trial, the first impulse still rose by 0.492 N·s between the two finest matched runs. The absolute peak therefore remains unresolved. Relative to the 0.0625 ms run, using the automatic window cut the ten-millisecond impulse discrepancy from 0.527 to 0.235 N·s at 120 N, and from 0.790 to 0.120 N·s at 60 N. Peak center-of-mass displacement over the same ten public ticks dropped from 0.140 to 0.064 mm and from 0.013 to 0.008 mm respectively. By 3.8 s the automatic 60 N run deviated by 1.57 mm versus 0.81 mm with the ordinary clock. A closer first impact alone cannot establish a more accurate subsequent trajectory.

The automatic selector measures the shortest distance from each oriented sole to the plane and the finite platform. A foot must clear 3 mm to arm the selector. An approaching sole within 1 mm plus two ticks of closing distance starts refinement. The first upward load ends the approach and retains ten further refined ticks. Both feet share one solver budget. In the first 3.8 s the selector used 14 refined ticks at 120 N and 17 at 60 N. In the 30 s runs it used 83 and 355 respectively, including later motion after the fall. The unpushed control crossed and recovered using 152 refined ticks.

## Step cost

Each row is the median of three independent 3,800-tick trials on logical CPU 2 of a Ryzen 9 9950X3D. Trials varied execution order. Other workstation jobs were active. Each measured step includes deciding the resolution and advancing the Bevy simulation. Trace serialization, replay rendering and file I/O are outside the timed interval. The JSON includes all individual p95/p99 values and breaks out ordinary and refined steps. Repeated trials produced identical traces and recordings.

| Push | Ordinary p95 / p99 | Automatic p95 / p99 | Continuous 0.25 ms p95 / p99 |
| --- | ---: | ---: | ---: |
| 120 N | 0.979 / 1.028 ms | 1.027 / 1.241 ms | 2.889 / 3.600 ms |
| 60 N | 0.946 / 1.103 ms | 0.866 / 1.104 ms | 2.542 / 3.360 ms |

## Reproduce the comparison

Use fresh output directories. Run the following from the source checkout. To use the Linux package, substitute `./bin/humanoid_terrain` for the Cargo command. The automatic lane exports one frame per public tick during refinement. Chromium verified all 1,937 frames across the two thirty-second recordings, checked 63,921 visual poses and shapes, and returned both recordings to time zero.

```bash
set -eu
export RUSTC_WRAPPER=
out=target/humanoid-landing-comparison
mkdir -p "$out"
run() { cargo run --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain -- "$@"; }
for push in 120 60; do
  start=3462
  if [ "$push" = 60 ]; then start=3569; fi
  prefix="$out/push-$push"
  args=(--push-n="-$push" --continuous --ticks 3800 --timings)
  run "$prefix-coarse" "${args[@]}"
  for cuts in 2 4 8 16; do
    run "$prefix-window$cuts" "${args[@]}" --reference-substeps "$cuts" --landing-window "$start..$((start+20))"
  done
  run "$prefix-auto" "${args[@]}" --reference-substeps 4 --auto-landing
  run "$prefix-whole4" "${args[@]}" --reference-substeps 4
  cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
    --bin humanoid_landing_check -- "$prefix-"{coarse,window2,window4,window8,window16,auto,whole4}
done
run "$out/full" --push-n=-120 --continuous --reference-substeps 4 --auto-landing
cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  "$out/full/replay" --server --replay --web-viewer 11582
```
