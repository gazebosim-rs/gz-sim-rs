<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Weight acceptance before the final transfer

The controller can help a foot bear weight sooner when it bounces during the **second-to-last placement**. It measures the normal impulses during a closed return, waits for the sole to recoil upward, then adjusts knee compliance. On the following placement, the bracing knee can shorten by up to 0.25 mm as the other foot takes load. The ankle opposes the bracing sole’s measured roll. Joint motors provide both corrections, and the contact solver determines the resulting impulses and sliding.

The plan length limits this response because an improvement on one placement can increase the load on the *other* foot several seconds later. The terminal catch retains its previous settings. Earlier placements use the previously qualified moving controller. The original response to a return that carries half the standing load remains available throughout the walk.

## Matched terrain 23003

The nine-placement course has 1 ms actuator ticks. The first seven landings agree with 1.4.0. The left foot first hits at 22.913 s and the right foot first hits at 25.996 s in both runs. Sustained support requires 30 consecutive milliseconds above one tenth of standing weight. Peaks below cover the first second after each touchdown. Sliding integrates contact-point speed, weighted by upward support impulse on each loaded foot.

| Measured quantity | 1.4.0 | Bounded walking controller |
| --- | ---: | ---: |
| Eighth landing, left sustained support | 87 ms | 83 ms |
| Ninth landing, right sustained support | 21 ms | 20 ms |
| Ninth landing, left / right 1 ms peak | 0.772492 / 0.782054 N·s | 0.769793 / 0.769470 N·s |
| Ninth landing, left / right 20 ms peak | 14.313781 / 14.721198 N·s | 14.247355 / 14.711189 N·s |
| Ninth landing, combined 1 ms / 20 ms peak | 1.262133 / 15.835898 N·s | 1.232431 / 15.831780 N·s |
| Ninth landing, left / right sliding | 2.578488 / 4.447724 mm | 2.493727 / 4.413482 mm |
| Full 29 s, left / right sliding | 83.393910 / 52.041606 mm | 82.779848 / 51.840483 mm |

[Open the gz-web-rs recordings](walking-foot-replay.md).

During the eighth landing the left foot briefly accumulated 0.063676 mm more sliding at 22.973 s. Its total over that landing and over the walk fell. On another retained nine-step course (1821719), the final and preceding controllers agree exactly. Both exceed 1.4.0 on the ninth landing by 0.018616 mm of right-foot sliding and 0.006129 mm on the left. The combined peak over 1 ms also rises by 0.002502 N·s on that landing. This difference predates the walking change.

Across 32 reserved nine-step terrains (28001–28032) and 16 reserved ten-step terrains (29001–29016), both feet’s measured landing outcomes and the final pose matched the preceding controller. The independent full-rate recorder also verified all 27 placements on courses 28001, 28017 and 28032.

Two low-contention repeats of the 29,000-tick matched walk gave whole-walk p95 step times of 2.291–2.329 ms for 1.4.0, 2.344–2.958 ms for the preceding controller, and 2.323–2.657 ms for the new controller. The ranges overlap and host load varied. The [qualification record](walking-foot-qualification.json) includes the additional release run that spent 11.5% of its time waiting for the host scheduler.

## Why the walking response has a horizon

Extending this same terrain to 10, 11 and 12 planned placements puts the eighth landing outside the new controller’s scope. The candidate, its preceding controller and the 1.4.0 tag produced byte-identical native measurements on all three courses. The comparison covered every 1 ms interval, recording all 31 link poses and linear/angular velocities, all 30 joint positions, speeds, target angles and efforts, the two foot impulses and loaded contact speeds, and the native substep count.

| Planned placements | Actuator intervals | Bytes compared per controller | SHA-256 of the native stream |
| ---: | ---: | ---: | --- |
| 10 | 32,000 | 135,040,000 | `72e6ebb3fcf1b08cd1a5847b919df21a0320ca10f7c8d89b58d646dbd454dd54` |
| 11 | 35,000 | 147,700,000 | `a941d822401f7c2a72ac6f1af23667a6c6486d8fb674a0e2f3dc63dc20b747a6` |
| 12 | 38,000 | 160,360,000 | `aef7624150beb1edd236756755e921ea82ce976e3845d3b6fae684187e56a37f` |

Two development experiments tested whether the measured improvement could safely carry farther.

| Experimental response | Measured result |
| --- | --- |
| Use the nine-placement control at the eighth landing of a ten-placement walk | At the tenth landing, the right foot's 1 ms and 20 ms peaks increased by 0.019078 and 0.049705 N·s. The left foot slid an additional 0.112799 mm. |
| If the outgoing foot is still moving under load, retain its measured horizontal sole position as a motor target after it next touches down | The outgoing foot reached 80.8 mm/s in the final motor rise before handoff. On a ten-placement walk the additional control reduced sliding at landing ten from 4.607930 / 3.045895 to 4.522209 / 3.006604 mm (left / right), and passed all individual and combined impulse limits. |
| Continue that second experiment to eleven and twelve placements | At landing eleven the right 1 ms peak rose by 0.005327 N·s, the combined 1 ms peak rose by 0.012328 N·s, and the left foot slid 0.009782 mm farther. At landing twelve the left 1 ms peak rose by 0.000155 N·s and left sliding increased by 0.006967 mm. Whole-walk sliding fell on both feet in both experiments. |

These local regressions set the scope for this iteration. The next development test for footprint control is a transfer that preserves individual impulses and sliding as walking continues beyond the next two landings.
