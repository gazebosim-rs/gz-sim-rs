# Twenty local physics checkpoints

These are twenty development increments across cloth handling, a single-machine warehouse, optional GPU grippers and a humanoid landing. The linked guides give the commands, measured limits and native recordings for each group. Installed preview binaries can regenerate the three CPU courses. The GPU recording also plays in the CPU preview.

| Increments | Open gz-web-rs | Reproduce and inspect |
| --- | --- | --- |
| 1–5, cloth | [Grasp and carry](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11578%2F) · [Open jaws](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11579%2F) | [Eight material and control cases](cloth-course.md) |
| 6–10, warehouse | [Moving decks and four sensors](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11580%2F) | [Setup and benchmarks](warehouse-fleet.md) |
| 11–15, GPU | [Four sample grippers](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11581%2F) | [Hardware run, accuracy and timing](gpu-gripper-live-actions.md) |
| 16–20, walking | [Recovery](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11582%2F) · [Fall](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11583%2F) | [Matched landing impulses, trajectories and cost](humanoid-landing.md) |

| # | Runnable increment | What the run established |
| ---: | --- | --- |
| 1 | Grasp a free folded swatch and carry it sideways | The 8.4 g cloth rose 151 mm and moved 22.29 mm sideways. |
| 2 | Use bilateral pad pressure to permit the lift | Open jaws failed the pickup check and the arm waited. |
| 3 | Open only when a finite receiver supports the cloth safely | In the edge trial the gripper held onto the cloth through 1,319 loaded readings outside the release margin. |
| 4 | Vary mass and stiffness and measure fold contact | Four crossed mass/stiffness cases placed successfully. A softer fold registered 17.02 µN·s of self-contact on landing. |
| 5 | Audit momentum, stretch and clearance throughout the transfer | Eight cases checked 34,400 actuator intervals. Both delivery and miss played and rewound in gz-web-rs. |
| 6 | Populate a fixed-density warehouse at two scales | 1,000 and 100,000 moving decks used the same spacing, public clock and sensors. |
| 7 | Sweep a sensor volume between successive readings | Four moving gates detected crossings between endpoints, checked against an independent moving-box calculation. |
| 8 | Remove a deck while the clock is paused | Its identity disappeared from the query. Reset restored the first full-fleet state digest. |
| 9 | Observe all public poses or a sparse sample | The two reader modes expose their separate costs. One and eight available CPU cores produced identical full-state digests and sampled recordings. |
| 10 | Compare indexed swept queries with an exhaustive scan | At 100,000 decks the indexed run reached 2.89× sparse and 2.49× full. Both 1,000-deck modes exceeded 100×. |
| 11 | Exercise mixed payloads and commands with live GPU actions | 2,048 copies of one gripper submitted 6,144 actions per tick, covering successful lifts, slipping loads and controls. |
| 12 | Keep held targets on the device through successive commands | Upload volume dropped 88%. Reset reproduced the full output digest. |
| 13 | Compare separate pad and table impulses with independent native robots | Sixteen CPU controls bounded the sampled landing impulse discrepancy at 0.72% over eleven ticks. Individual pad totals differed by up to 10.8%. |
| 14 | Time the complete action, simulation and dense observation path | The RTX 5090 achieved 356,612 robot-steps/s at the median. Its observed p99 increased from 9.71 to 16.20 ms on the shared workstation. |
| 15 | Replay samples from that measured dense batch | All 928 displayed poses matched the dense run. The CPU preview serves the portable recording. |
| 16 | Reproduce the incoming state before each of two humanoid landings | Every fixed-window trial matched the ordinary run’s public physics trace byte for byte through the chosen split. |
| 17 | Change contact resolution for exactly the impact interval | Four fixed-window references use 2, 4, 8 and 16 native steps per public tick for 20 ms, holding the actuator clock at 1 ms. |
| 18 | Independently integrate impact and compare the trajectory | The first 120 N impact continued changing between the two finest runs. The ten-millisecond integral was less sensitive. |
| 19 | Automatically request and release the finer contact clock | The sole clearance predictor selected 14 and 17 of the first 3,800 ticks respectively. It bounded the 10 ms impulse discrepancies to 0.235 and 0.120 N·s against the finest matched runs. |
| 20 | Measure the automatic policy and replay both long-run outcomes | Step p95 stayed below 1.03 ms in the median trials. The 120 N push recovered and the 60 N push still caused a fall. |

The principal scaling bottleneck is observing a populated warehouse every tick. The next local iteration should time the work of updating and publishing all public poses separately, then compare an improved implementation at the same density and sensor demand. The walking priority is to establish convergence of the first contact impulse and isolate why the smaller push still leads to a fall. The optional GPU route also needs better tail latency and tighter slip and pad-force agreement. Distributed deployment stays contingent on a demonstrated single-machine capacity need.

[Preview verification and coverage](local-preview-qualification.md) · [Build the preview](../../LOCAL_CPU_MVP.md#build-the-installable-preview) · [Installed commands](../../LOCAL_CPU_PACKAGE.md#transfer-cloth-run-a-warehouse-and-inspect-humanoid-landings) · [Roadmap](../../PHYSICS_RELEASE_ROADMAP.md)
