<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Current delivery: v2.4.0 warehouse navigation (R30–R32)

The owner authorized this release through completion on 2026-12-23. Base Main is
`7e674f7ee75bd71e49fcc2cb6c9eaef778bf909e`, the shipped v2.3.0 warehouse release.
Preserve integrated payload/walking work, Fuel, the live demo and pending trees.

R30 adds bounded waypoint routes with turns, configured pickup/drop-off points,
arrival tolerances and mission timeouts. R31 adds lidar-based temporary-obstacle
stops and resumption on a fresh clear scan, with a bounded permanent-blockage
outcome. R32 adds clear/temporary/permanent scenarios, exact same-build reset
comparison, first-field diagnostics and mission visibility in recorded archives.
Use actual DiffDrive dynamics, odometry and lidar. Cargo remains kinematic;
no general path planning, SLAM, ROS/Nav2, physical lifting or payload reaction
forces are claimed. Additional walking development is outside this release.

Bound CI efficiency changes to measured serialization in authenticated coverage
object decoding. Retain every producer, RAW input, coverage threshold and audit.
Complete implementation, regression source, documentation and independent review
before one consolidated verification cycle; batch actual failures before affected
reruns. Reuse eligible evidence and warm compiler storage. Require normal hooks,
strict coverage, exact hosted/downstream checks, independent local/official audits,
fresh installed scenarios and browser proof unless explicitly waived for v2.4.0.
The v2.3.0 browser waiver does not transfer. Integrate into authoritative Main
before tagging and pass trusted-Main release admission before publication.
Report inclusive timing including failures and waits; 45 minutes is a goal.

## Acceptance

- Two robots collect their own payloads, turn along explicit waypoints, settle
  at their drop-off points and release cargo within documented tolerances.
- A temporary obstacle causes an observed stop; after removal the robot resumes
  from fresh lidar evidence and completes its route. A permanent obstruction
  reaches a bounded blocked outcome while the other robot delivers.
- A complete reset restores obstacles, sensors, attachments and route/controller
  state; a second epoch with different batching reproduces every observed frame.
- Invalid route coordinates, excessive inputs, incompatible bounds and failed
  missions produce explicit errors; incomplete runs never emit a passing receipt.
- Record actual requested/effective commands, observations and archive poses;
  trace comparison names the first differing step and JSON field.

## Prior release

v2.3.0 is immutable at the selected Main base and published at
https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/v2.3.0 . Its nonbrowser gates
passed; browser qualification was WAIVED BY OWNER / UNVERIFIED for v2.3.0 only.
Original failures and that exception remain historical evidence.
