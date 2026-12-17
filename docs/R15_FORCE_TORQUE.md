<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# R15: ideal world-hinge reaction sensor

R14 is accepted on Main `32ac13ca92269147c12e8c3bc238dbac20c7f63d`.
R15 adds a bounded measured constraint-reaction sensor toward the existing 2.0
robot-application milestone. Commit `5b488b68` passed local normal and independent
DATA on Main `32ac13ca`; integration onto Main `3ec266af` requires combined-source
qualification. No R15 acceptance, release tag or broader manipulation support is
claimed by this contract.

## Supported input

One ideal `force_torque` sensor on one unactuated, unlimited WORLD-mounted
Rapier f64 revolute joint in a single-body, single-model world. The joint's
three constrained translations and two constrained rotations produce the
measured reaction. There is no actuator torque on its free rotation axis.
Existing robot/joint admission remains unchanged outside this selected sensor.

Reject additional joints/bodies, contacts, reduced or switchable articulations,
motors, damping, springs, force/wrench command systems, other backends and
unsupported sensor metadata before constructing the selected world. The ideal
sensor accepts no noise, plugins, metrics or visualization request. Runtime
identity, topology and solver checks must invalidate observations if the admitted
configuration changes. There is no invented zero reading for an unsupported or
failed solve.

## Measurement

Record the actual constraint impulses applied to the child, including every
completed native substep and relaxation, at the solver's actual row/Jacobian
cut. Accumulate once per substep; the last stored scalar joint impulses alone
are not a wrench. Convert linear impulse (N s) and angular impulse (N m s) to
full-public-step average force (N) and torque (N m) using that step's duration.
The measurement timestamp is the end of the completed public step.

Torque is about the fixed WORLD joint origin. Finite solver displacement of the
child anchor can contribute a small free-axis moment about that fixed origin;
this is not an applied motor torque. SDFormat `frame` selects only
the orientation: parent, child or sensor, evaluated at the completed sample cut.
Sensor translation never changes the torque reference. `parent_to_child` is
the reaction on the child; `child_to_parent` reverses both vectors. Defaults
retain the parsed SDFormat Child / ChildToParent semantics. The canonical
`gz.msgs.Wrench` carries acquisition stamp, `frame_id` and stream `seq`; force
and torque are present, and `force_offset` is absent. This is interval-average
constraint feedback, not a command echo, contact wrench or instantaneous
six-axis instrument model.

Recording is opt-in and demand-activated. An absent sensor has no recorder,
callback, publisher or sensor buffer. Under the default subscriber policy, no
matching consumer means no sample; explicit `InterestPolicy::Always` selects acquisition.
CameraInfo or unrelated sensor demand cannot activate this family. Pause cannot
republish an old measurement. Rate limiting selects completed-step samples and
does not average across skipped intervals. Reset clears sample/cadence/sequence
and restores the original loaded identities; removal and shutdown retire the
owned weak leases and recorder. Existing joint construction already disables
sleep for the selected hinge body; the sensor adds no separate sleep policy.

## Reference and acceptance

The reference is a 2 kg body with COM `(1,0,-1)` metres, a joint at the origin,
free Z rotation and gravity `(0,0,-10)` m/s². At rest, the parent-to-child world
reaction is force `(0,0,20)` N and torque `(0,-20,0)` N m. Independent moving
pendulum, rotated-axis/frame, opposite-direction, timestep/substep and warmstart
controls must also pass; a static gravity example alone is insufficient.

Complete implementation, meaningful regressions, documentation and independent
Source review before one consolidated final verification cycle. Preserve normal
staged hooks, strict line/region coverage, exact hosted CI and independent audits.
Measure all setup, cache I/O, builds, tests, evidence and owned cleanup inside
one deadline below 45 minutes. Reuse only checks whose input closures remain
unchanged; changed physics, scene and server evidence needs fresh qualification.
A timeout is failure. No per-edit tests or lint runs, weakened gate, background
cache warming or renewed nested deadline is authorized.

No installed-package format or viewer change is selected. Real canonical wire
acquisition, pause/reset/reacquisition, removal, stale/invalid input rejection and
owned shutdown are required. R14's installed camera package and existing accepted
releases remain unchanged. Independent applicability review retains that proof
at its original package identity: R15 changes no package format or browser flow.
A new R15-linked distribution would require fresh package and clean-install proof. R15 does not claim ROS 2, a general arm load
cell, contact feedback, fixed-joint sensors, sensor noise or full Gazebo parity.
Fuel, pending/frozen trees, original verification evidence and the persistent
manual demo are preserved.
