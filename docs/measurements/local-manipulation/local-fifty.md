# Fifty local physics development phases

This campaign follows the release roadmap from contact accuracy through single-machine observation, GPU batching and a wheeled robot on mixed surfaces. Each group has an executable, independent checks and a gz-web-rs recording. The numbered guides record which limits the measured workloads meet.

| Phases | Runnable increment | Evidence |
|---|---|---|
| 1–12 | Measure a suspended gripper as its grasp begins slipping on CPU and GPU | [Gripper slip course](gripper-slip-course.md) |
| 13–24 | Read the motions of a large Bevy warehouse in bulk and compare with the public ECS data | [Warehouse observations](warehouse-bulk.md) |
| 25–36 | Drive and observe two different robot topologies in the same GPU population | [Mixed GPU robot course](gpu-mixed-course.md) |
| 37–46 | Drive a stock Gazebo robot across mixed-traction surfaces | [Wheel contact and braking](traction-course.md) |
| 47–50 | Verify repeatable solver outcomes, coverage, native playback and the installable preview | See below |


## What the four courses established

* **Gripper slip.** With the stiff-contact reference, both solvers first registered the suspended sphere slipping at 962 ms in the release case. The pad reactions were 1.580 N and 1.579 N. The ordinary, more compliant CPU reference releases at a different load. [Fixtures, assumptions and reaction measurements](gripper-slip-course.md)
* **Warehouse.** Reading 100,000 decks at the same simulation clock took 0.941 ms for the median bulk read and 1.108 ms for the median scalar read. Across matched processes, complete throughput improved from 2.53× to 2.73× real time, but whole-tick p95 rose from 8.45 to 11.52 ms. [Read costs and complete tick timings](warehouse-bulk.md)
* **Two GPU robots.** A fixed 1:1 mixture of 1,024 arms and 1,024 grippers ran at 3.00 million robot-steps/s on the RTX 5090 with typed commands and dense observations. Two separate Bevy worlds reached 2.32 million on the same workload. The maximum sampled path discrepancy against CPU physics was 0.673 mm. This benchmark times the packed numeric path. The SDF sensor and link publications have their own benchmark. [Hardware and accuracy](gpu-mixed-course.md)
* **Wheel traction.** With the left wheel on ice and a straight command, the robot turned 48.9°. The limiter reduced the heading change to 9.1° and the distance traveled to 0.55 m from 1.16 m. Braking after a dry-to-ice transition remained limited by available grip. [Wheel measurements and controls](traction-course.md)

## Phases 47–50

| Phase | Qualification | Outcome |
|---:|---|---|
| 47 | Repeat from reset, vary worker count, and run regression controls against the shared source. | The older 2,048-gripper population kept its complete publication digest. Mixed robots reproduced the two independent worlds. One- and eight-thread wheel and warehouse runs reproduced their traces and recordings. All 545 tests in the three CPU library runs passed, as did all 56 GPU library tests together with physical hardware enabled. |
| 48 | Instrument the changed code on the CPU and GPU and exercise both valid and rejected inputs. | All four focused scopes exceeded 95% on both lines and mapped regions. Changed region coverage was 95.12% for gripper slip, 99.49% for warehouse, 95.92% for the mixed batch and 96.45% for wheels. See each guide for its denominator, inclusion rules and separate audit-tool coverage. |
| 49 | Publish measured recordings and verify native playback. | Chromium verified and rewound 564 gripper frames across four views, 181 warehouse frames, 41 mixed-robot frames and 262 wheel frames. The slip archive includes twelve physics cases on both solvers, and the traction archive includes 42 surface, command and limiter combinations. |
| 50 | Build the CPU preview and GPU supplement from a clean upstream checkout, then reproduce the results using the installed executables. | Both packages passed in separate unprivileged, read-only Ubuntu 24.04 runtime containers with networking disabled. The GPU supplement ran on the physical RTX 5090 and reproduced both recorded gripper streams and the mixed-robot sample. The CPU install reproduced the five earlier course recordings, the two split-ground drives, and scalar and bulk observations of the 100,000-deck warehouse. |

The two locally qualified Linux preview packages use revision `6fa8bd25759d4d6e889e558386f317e12aa03006`. The CPU package includes both GPU recordings for playback. The GPU supplement regenerates trials on hardware with shader f64 support. The broad repository release and 100× full-observation fleet gates remain open. [CPU checksums and installed outcomes](local-fifty-cpu-install.json) · [GPU checksums and installed outcomes](local-fifty-gpu-install.json) · [Hosted run for the integrated source](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46285175850)

## Run the previews

| Course | Open gz-web-rs | What to look for |
|---|---|---|
| Suspended gripper | [Release the load](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11588%2F) | A weakening grip lets the suspended sphere slide and land. CPU and GPU recordings for each case are included. |
| Warehouse | [Watch the swept sensors](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11589%2F) | The viewer samples three decks while the simulator reads motions from the full fleet. |
| Mixed GPU batch | [Watch the arms and grippers](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11590%2F) | The arms reverse direction. Grippers with friction lift the sphere, while open or frictionless controls leave it on the table. |
| Wheels on ice | [Governor on](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11591%2F) · [Governor off](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11592%2F) | The left wheel spins on the blue low-friction tile. Limiting spin trades travel distance for heading accuracy. |

The links use the local viewer on port 8082. Press Play once the scene loads. The package guides explain how to reproduce or serve each recording after moving the preview to another machine. [CPU preview](../../LOCAL_CPU_PACKAGE.md) · [Optional GPU programs](../../LOCAL_GPU_PACKAGE.md)
