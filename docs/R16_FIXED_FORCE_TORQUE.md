<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# R16: ideal world-fixed reaction sensor

R15 is accepted on Main `e86a2836e49941384ee6b662877c937a904fd9ec`.
R16 extends its measured reaction sensor to one world-mounted fixed joint.
The current integration base is Main `993aa9fb924fd8ffe25a4d09549db621e628527c`
(including the already released 2.0.0 and D36 application plugin claims).
This is a bounded source feature toward the retained robot-application milestone;
it does not select a new distribution, release tag or viewer workflow.

## Supported input and measurement

One ideal `force_torque` sensor on one fixed joint between WORLD and one dynamic
Rapier f64 body, in a single-model world. Fixed joints have no authored axes.
The selected sensor uses the native impulse solver with all six axes constrained.
Existing reduced fixed-joint and MultiFidelity construction remain unchanged.
The sensor does not admit general Rapier fixed trees, multiple bodies, contacts,
motors, external wrench systems, reduced/switchable articulations or noise.
Unclaimed plugins and incompatible built-in system configurations remain refused.
Application-owned plugin claims follow the accepted D36 embedding policy: their
records are preserved for the application, not interpreted as built-in systems.
Claiming a name does not qualify arbitrary application-applied forces or topology.
All R15 metadata, simple-collider and physical-owner restrictions remain.

Accumulate the actual applied linear and angular constraint impulses across every
native substep, including relaxation, then divide by the completed public step
duration. Force and torque are interval averages. Torque is about the authored
WORLD joint origin; sensor translation never moves that reference. Parent, child
and sensor select orientation only. Parent-to-child reports the reaction on the
child; child-to-parent reverses both vectors. Preserve SDFormat defaults.

Use the existing canonical `gz.msgs.Wrench` with acquisition stamp, `frame_id`
and stream `seq`, present force/torque and absent `force_offset`. Keep unmodified
upstream Rust Zenoh and the existing transport implementation. No schema changes.
No sensor means no observer or buffer. Default acquisition requires matching
demand; `InterestPolicy::Always` remains an explicit override. Preserve cadence,
pause, reset, reacquisition, removal, fault invalidation and owned shutdown.
Unsupported or incomplete solves must never produce an invented zero sample.

## Independent reference and acceptance

A 2 kg body with COM offset `(1, 0.5, -0.75)` m from the joint origin and gravity
`(2, -3, -10)` m/s² has stationary parent-to-child world reaction
`F = (-4, 6, 20)` N and `T = (14.5, -17, 8)` N m. Keep inertial pose at the link
origin and express this offset through the link pose. A nonzero initial angular
velocity must also close the measured momentum balance about the formerly free
hinge axis. Static gravity alone cannot prove the sixth constraint.

The runnable reference world is
[`r16_force_torque.sdf`](../crates/gz-sim-scene/tests/fixtures/r16_force_torque.sdf).
It publishes on `/r16/wrench` when a matching consumer requests samples.

Regressions cover tilted gravity and offset moments, timestep/substep and
warmstart variation, observed/unobserved trajectory equality, invalid topology
and demand/reset/removal. Scene checks cover all three frames, both directions,
translated sensor invariance and admission/rejection. Real Zenoh checks validate
fixed-joint Wrench values and acquisition/reset/removal lifecycle. Retain R15
hinge and negative tests.

Complete implementation, regression source, documentation and independent source
review before one consolidated verification cycle. Use warm compiler caches;
changed Rust requires current product qualification. Reuse only evidence with
unchanged input closure. Keep normal staged hooks, strict production coverage,
hosted CI and independent local/official audits. Prepare the existing audit
callers alongside implementation and bind local/hosted counts separately to
their actual completed execution rosters. No new reporting framework is needed.

Aim for verification within 45 minutes and an iteration far shorter than R15's
14-hour elapsed span. This is a performance goal; retain finite operation/fault/
cleanup watchdogs and report all retries, queues, transfers and audit time.
Batch actual failures before affected reruns. Do not replay completed checks for
status reporting. Preserve Fuel, the live demo, pending/frozen trees and original
evidence. R14 package/browser proof retains its original identity; a new
distribution would need its own applicable package and clean-install proof.
