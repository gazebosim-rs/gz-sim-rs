<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Current delivery: v2.3.0 warehouse missions (R27–R29)

The owner authorized the proposed next release through completion on 2026-12-23.
Base Main is `23dc5b4810739b265ae965a5367e2a9b73787850`, preserving payload
carrying, walking work and the accepted release-admission corrections.

R27 supplies a bounded, validated simulation-step command timeline and recorded
inputs. R28 supplies two separately sensed robots delivering kinematically carried
payloads on defined warehouse lanes, plus an independently obstructed route and
full reset. R29 supplies first differing step/field diagnostics, mission/payload
visibility and the documented launch, complete, record, reset and reproduce flow.
The mission is a simulation example, not general navigation or a robot safety system.
No SLAM, ROS/Nav2, physical lifting or payload reaction force is claimed.

Complete the whole code, meaningful regression and documentation batch and
independent review before consolidated verification. Reuse valid evidence and
warm caches under existing gates. Require normal hooks, strict coverage, exact
hosted/downstream checks, independent local/official audits, installed application
and actual browser proof. No prior browser waiver transfers to this release.
Integrate into authoritative Main before immutable v2.3.0 publication through
the maintained release-admission route. Preserve Fuel, the persistent demo,
frozen/pending work and original evidence. Report inclusive elapsed time,
including failures and waits; 45 minutes is a performance goal.

## Acceptance scenarios

- Both robots carry and deliver their own payload at the defined destinations.
- A moved obstacle blocks one lane through lidar evidence; the other delivers.
- Reset removes carries and controller state, then the same inputs reproduce each frame.
- Commands use integer step boundaries independent of batching or wall-clock pacing.
- Malformed, excessive, duplicate or out-of-order command logs fail before stepping.
- Comparison reports the first differing step and state field, including length mismatches.
- gzweb shows recorded robots and cargo with mission state; qualification has finite cleanup.

## Build reuse

Exact v2.3.0 version-only manifest/lock bytes retain the existing compiler-cache
namespace. This accelerates build products only; changed product checks and strict
coverage are fresh. Historical reuse policies and failed evidence remain intact.
The new warehouse executable is registered as a runtime companion; compilation
identity is separate from the executable workflow tests and installed qualification.
