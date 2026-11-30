# GPU live control for 2,048 independent grippers

Sending a held actuator command now leaves the corresponding target unchanged on the device. The engine uploads the batch when any target changes, after a reset, or when a failed step requires restoration. Both the dense action API and the individual gripper API retain atomic input validation. All joint readings, poses and contact impulses were bit-identical to the previous implementation at every public step, including after reset. [Hardware measurements](gpu-gripper-live-actions.json)

![Three grippers lift their loads while the frictionless gripper leaves its sphere on the table](gpu-gripper-live-actions.jpg)

## Robot workload

The scene contains 2,048 independent copies of one planar mechanism, each with three actuated prismatic joints, finite finger pads, a free sphere and a table. Eight groups of 256 vary payload mass, friction and commands, including open, stationary and delayed-release cases. Within each group the lift and release timings and the lift height vary. Qualification covers this shared robot topology and fixed collision profile. Mixed robot topologies and cross-environment contacts remain future work. [Scene and command details](gpu-gripper-population.md)

Each episode submits 6,144 joint commands and reads all 6,144 joint states and all environment contact observations on every one-millisecond step. Four GPU substeps advance the physics inside each public step. All 1,024 successful lifts cleared 100 mm, and the other 1,024 controls or slipping loads stayed on or returned to the table. Reset restored the identical full-episode output digest. This includes joint sensor readings, sphere states, commands and contact impulses.

## Accuracy at landing

Sixteen independent f64 Rapier runs cover the first and last member of each group. They apply the same action schedule with feedback from their own joint states at 62.5 µs substeps. Each reported contact impulse sums the substeps within the same public millisecond. The receipt lists individual pad and table normal impulse totals, summed absolute tick differences and worst tick differences for every reference environment. [Per-contact data](gpu-gripper-live-actions.json)

* All eight reference loads lifted and released by the gripper hit the table in both solvers. The peak landed within one public tick of the reference. Summing eleven ticks around each solver’s peak gave a maximum difference of 0.714%. The runner enforces a 2 ms and 2% tolerance and checks that the other eight controls have no large late impact.
* Peak table impulse could differ by 0.503 N·s at the very same timestamp when the two solvers placed impact on adjacent ticks. Over the full second, the largest accumulated table impulse discrepancy was 0.019 N·s, and the largest pad impulse discrepancy was 0.473 N·s (maximum relative pad error 10.8%).
* The largest trajectory error during successful lifts was 2.223 mm over the full path. The low-friction slipping payload had 9.612 mm maximum path error. High-resolution slip dynamics and pad load accuracy remain open.

## Performance

The full Bevy simulation ran on an RTX 5090 with Vulkan f64, driver 595.99.02, and a Ryzen 9 9950X3D. The time includes submitting actions, simulation, dense device readback, sensor publication and checking all outputs. Aggregate throughput counts individual robot steps. p99 measures a complete observed public step for all 2,048 robots. The first two rows show median episode values across three processes with one reset each, and the last two repeat the comparison across two processes per build pinned to CPU cores 0 through 7.

| Live command route | Robot steps/s | Observed p99 | Device dispatch p99 | Upload / 1,000 ticks |
|---|---:|---:|---:|---:|
| Previous | 383,009 | 9.71 ms | 1.110 ms | 851,968,000 B |
| Updated | 356,612 | 16.20 ms | 0.391 ms | 102,236,160 B |
| Previous, pinned | 394,536 | 10.73 ms | 0.366 ms | 851,968,000 B |
| Updated, pinned | 363,993 | 18.34 ms | 0.368 ms | 102,236,160 B |

The change eliminated 88% of uploads for this mixed command schedule. Every run exceeded the design target of 10,000 robot steps/s. Median throughput fell roughly 7% and p99 increased in both comparisons on the shared workstation. Individual episodes varied substantially with other jobs running. Latency optimization remains open. Readback stayed at 852,000,000 B per episode because every robot published dense observations. Physical state occupied 851,968 B and explicit device and readback buffers totaled 1,704,000 B. Peak process RSS was 696–739 MiB in the updated unpinned runs. Driver-private memory is outside this count.

## Run the simulation

Use the exact name of an f64 Vulkan adapter available to the process. The example writes the generated SDF, per-tick timings, dense-run sample poses and qualification receipt into the output directory.

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-scene --features gpu-batch \
  --example gpu_gripper_population -- --live-actions 'NVIDIA GeForce RTX 5090' \
  2048 artifacts/gpu-control-run
```

## Replay in gz-web-rs

The offline recording contains the first four environments from the run. The viewer checked all 29 visual poses and shapes in all 32 frames against the corresponding states from the full simulation, then rewound. The replay uses the regular CPU CLI and the gz-web-rs frontend. From the repository root, unpack the archive and start playback, then open the viewer with its frontend running on port 8082. [Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11581%2F) · [Download the replay](gpu-gripper-live-replay.tar.xz)

```sh
mkdir -p artifacts/gpu-control-preview
tar -xJf docs/measurements/local-manipulation/gpu-gripper-live-replay.tar.xz \
  -C artifacts/gpu-control-preview
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli --bin gz-sim-rs -- \
  artifacts/gpu-control-preview/four --server --replay --web-viewer 11581
```

## Regression coverage

Five gripper regressions passed, including per-tick agreement with the scheduled command route and its independent input ordering. The hardware test now checks that a held action sends zero bytes and that a changed action is uploaded. The instrumented scheduled and dense paths covered 7/7 changed executable lines and 12/12 changed regions in the engine, plus 44/46 lines and 103/105 regions in the installed qualification example. The two uncovered regions format the lane ID on failed numerical gates. [Coverage counts and run receipts](gpu-gripper-live-actions.json)
