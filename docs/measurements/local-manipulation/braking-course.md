# Stopping a wheeled robot at a marked line

The robot learns stopping distance from three physical stops on each surface in each travel direction. It then uses the surveyed boundary between dry and icy ground, its measured axle position and its current speed to decide when to issue the zero-speed command. The driver and observer operate at 1 ms even when the physics runs at 0.5 ms.

## Acceptance criteria

For held-out forward trials the target is a final axle position within 50 mm of the marker on each uniform surface. On a dry-to-ice transfer the target is at least a 50% reduction in peak overshoot compared with braking at the line. Measure the signed endpoint error, including early stops, for both material transitions and for a 100 ms command delay. A stop requires 150 consecutive public observations with planar speed below 5 mm/s. Reverse, reset and finer-step runs check transfer of the calibration. The task uses simulated axle state, an authored surface map and known actuator delay.

## Results

Near 0.5 m/s the same forward-moving vehicle needed **0.125 m on dry ground and 2.905 m on ice** after the zero-speed command. In the dry-to-ice stop, braking at the line overshot by 2.977 m. Predicting with the drawn seam reduced that to 164.5 mm. A separate pass at 0.32 m/s measured both wheels transferring their load **6.75 mm before the geometric seam**. Using that measurement reduced the overshoot to **7.5 mm**. A second target and speed gave 5.5 mm. The calibration stayed fixed for both trials. [All twelve calibration stops and 25 route trials](braking-course.json)

[![The ordinary robot has slid beyond the two posts at left. The surveyed robot stops with its axle between them at right.](braking-course.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11604%2F)

[Watch the surveyed stop](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11604%2F) · [Watch the line-triggered stop](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11605%2F)

| Phase | Experiment | Result |
|---:|---|---|
| 87 | Measure three forward and three reverse braking curves on each of two finite friction surfaces, using commanded speed and physical axle measurements. | At forward speeds near 0.20, 0.35 and 0.50 m/s, stops took 0.020, 0.061 and 0.125 m dry and 0.449, 1.423 and 2.905 m on ice. |
| 88 | Interpolate stopping work against squared speed, then invert it to predict how much speed remains when crossing a seam. | The same implementation works in either direction. Analytical piecewise-constant deceleration tests check crossing, stopping short, extrapolating and reversing the route. |
| 89 | Issue the zero-speed command at a marked line, measure the signed error and require 150 ms of rest. | Forward overshoot was 88.5 mm dry, 1.055 m on ice and 2.977 m after crossing onto ice. |
| 90 | Measure wheel spin from the 50 Hz encoders, chassis acceleration from the last 20 ms and wheel spin-down time from the stock motor's acceleration limit. | On uniform ice at a requested 0.42 m/s, rolling curves alone overshot by 85.4 mm. Accounting for spin stopped 0.52 mm short. The held-out dry run overshot by 0.32 mm. |
| 91 | Predict braking across each material transition at the geometric seam. | Dry-to-ice overshot 164.5 mm. Treating the entire route as dry overshot 2.851 m. Ice-to-dry overshot 0.39 mm. |
| 92 | Run a fresh independent survey at 0.32 m/s and use the contact-load transition as the boundary. | Each wheel had to carry at least 0.001 N·s and transfer 90% of its load. On the forward dry-to-ice course the measured boundary was X = 1.14325 m. Overshoot fell to 7.49 mm. |
| 93 | Move the posts and change approach speed without changing the survey speed or the braking profiles. | At X = 1.80 m and 0.42 m/s the robot overshot by 5.48 mm. At X = 0.70 m on ice-to-dry ground and 0.30 m/s it overshot by 0.064 mm. |
| 94 | Delay commands by 100 and 250 public ticks and project the chassis and wheel speed to the actuation time. | The icy run issued its trigger earlier by precisely 100 and 250 ms and applied zero at the same physical tick, 5205. The dry-to-ice surveyed run also matched the zero-delay brake tick with a 100 ms delay. |
| 95 | Calibrate reversing independently, test backward stops and reject mismatched or nonmonotone profiles. | Reverse at a requested 0.42 m/s stopped 1.03 mm short on ice and 0.28 mm past the marker on dry ground. |
| 96 | Halve the physics step, preserve the public clock, replay the run after reset and compare one and eight Bevy threads. | Surveyed dry-to-ice overshoot changed from 7.49 to 8.69 mm with the finer solve. The one- and eight-thread runs produced identical public traces, survey frames and stop recordings. |

On the dry-to-ice trial the robot had to commit to braking **before** its wheels encountered the low-traction material. This is a surveyed straight route with a known delay and local simulator state. Unknown patches, cornering, grades and changing tyre properties need their own qualifications. Timing samples are recorded in the measurements file and include concurrent development load.

## Reproduce

Build the example once. Use a fresh directory per trial and place the options describing the vehicle and clock before the study name. The four commands below generate the two profiles and the main comparison from source.

```sh
RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example traction_course
drive=target/release/examples/traction_course
"$drive" target/brake-dry --surface dry calibrate-brake
"$drive" target/brake-ice --surface ice calibrate-brake
"$drive" target/stop-surveyed --surface dry-to-ice --verify-reset stop-at --survey-edge --marker-x 1.55 --dry target/brake-dry/profile.json --ice target/brake-ice/profile.json
"$drive" target/stop-at-line --surface dry-to-ice stop-at --mode at-line --marker-x 1.55 --dry target/brake-dry/profile.json --ice target/brake-ice/profile.json
```

The output includes the SDF, one physical observation per public millisecond, signed marker error, timings and native recording. The surveyed route includes a second recording of the slower crossing. Chromium played and rewound both stops, checking 2,200 displayed shape/pose records over 220 frames. To play another trial, serve its replay directory with the installed binary. [Portable profiles and recordings](braking-course.tar.xz)

```sh
target/cpu-tools/bin/gz-sim-rs --server --replay --web-viewer 11604 target/stop-surveyed/replay
```

Eleven Rust regressions passed, including actual calibrated stops, invalid profile and route admission, missing wheel support, survey timeouts and storage failures. The tests compare the consecutive rest window and applied commands with the traces, and the displayed wheel centers with the physical axle. The 25 route trials cover 188,994 public observations. LLVM covered 385/390 changed executable lines (98.72%) and 672/697 changed mapped regions (96.41%) across the course.
