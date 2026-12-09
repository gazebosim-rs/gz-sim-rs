<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Joint effort commands

`DynamicBackend::add_joint_effort(id, torque)` accumulates generalized torque in
Nm, positive along increasing joint angle. DART and MuJoCo support their existing
world revolutes. Rapier supports world and fixed-parent revolutes with either
impulse or reduced coordinates. Moving-parent Rapier effort remains explicitly
unsupported. This API does not enable finite position limits or new joint types.

DART stores commands by stable joint ID, separately from world wrenches. Scalar
inputs and their accumulated sum must be finite and at most 1e60 in magnitude.
The next successful nonzero step consumes them once. A zero step, rejected input,
failed preparation or native step refusal preserves admitted commands. Successful
joint/body retirement and either reset discard the affected pending efforts.
Initial-state snapshots contain construction state, not queued commands; preparing
a reset leaves current commands intact until that reset is applied.

Preparation projects each world-hinge effort onto its stored unit world axis and
combines it with the child's external COM torque. This is work-conjugate because
the hinge's angular Jacobian is that unit axis, including rotated links and offset
anchors. A temporary overlay checks all combined components before native state
changes. Existing world wrenches remain intact if a combination exceeds 1e60.
Commands remain bounded by registered joints. The no-effort path avoids the
extra map clone; active commands currently require a temporary wrench overlay.
Throughput and broader actuator support remain separate work.

## MuJoCo

MuJoCo accumulates finite scalar inputs with a finite sum. After settling pending
model edits, it resolves each joint's current DOF address and writes directly to
`mjData.qfrc_applied`. This is generalized force, with no actuator or world-frame
projection. Written indices are cleared after every native step attempt; the
pending queue is consumed only on success. Joint/body retirement and both resets
clear the affected commands, including after DOF addresses change.

Native fatal-warning behavior remains adapter-specific: MuJoCo resets its data
and reports a typed error. Queued joint effort survives for explicit cancellation
or retry, while world wrenches keep their existing attempted-step consumption.
This is not DART's previous-state rollback. No automatic retry or new solver
setting is introduced.

## Rapier

Rapier stores finite scalar commands with finite accumulation by stable joint ID.
For world and fixed-parent hinges, the joint axis stays fixed in world coordinates;
a world torque along that axis is the work-conjugate generalized force. The
mapping uses the parent's actual rotation and the stored joint frame. Before
stepping, it validates all accumulated child torques and their combination with
existing world wrenches. A failed combination preserves state and both queues.
The advancing step consumes effort once and clears the touched user wrenches
through the existing path. Zero steps preserve it; joint/body retirement and
both reset paths discard it. Initial-state capture excludes pending commands,
and foreign reset errors leave them intact.

Joints with dynamic parents reject effort before scalar validation, even when
currently stationary. A private world-couple prototype passed simple coaxial
controls but failed a retained rotating-parent physical probe. The mapping across
solver stages and native integration fidelity remain unqualified. Moving-parent
effort stays unsupported until that conformance work is complete. Solver and
integrator settings remain unchanged.

## Loaded scene input

`gz_sim_scene::queue_joint_effort(&mut sim, entity_id, torque)` accepts a loaded
joint's public entity ID and torque in Nm. It validates that joint's scene
bindings and backend ownership, then uses the backend's existing deferred queue.
It introduces no second command buffer or additional stepping system. Additive
commands survive paused ticks and are consumed by the next successful advancing
step; reset and model retirement cancel them through existing backend lifecycle
operations. Backend capability and accumulation errors are reported on admission.
A simulation runtime fault is terminal; this API does not retry a failed run.

Loaded world revolutes are supported by DART, MuJoCo and Rapier. Rapier loaded
joints with dynamic parents retain their explicit unsupported-effort error.
Invalid IDs, incorrect entity roles, missing or inconsistent bindings, foreign
backend replacement and nonfinite input reject commands without discarding an
already admitted effort. Joint handles remain backend-owned implementation data.

Scene controls cover all three engines, additive and opposite-sign commands,
pause, both reset paths, retirement, stale IDs, binding corruption, backend
replacement and overflow. Loaded DART and Rapier also match the existing native
DART six-pulse rate fixture at its unchanged 1e-12 tolerance. This is one-shot
programmatic input. Persistent ApplyJointForce controllers, their SDF plugin
configuration and transport subscriptions remain separate work; no system or
upstream test completion is claimed by this wrapper.

## Persistent programmatic force

`set_joint_force(&mut sim, entity_id, torque)` replaces a loaded joint's persistent
force. `JointForceCommand::torque()` exposes that latest value. The Bevy preparation
system adds it to the existing one-step backend queue once per advancing step,
after joint preflight. Paused ticks retain the value without accumulating effort.
Zero stops future forcing; unrelated one-step commands remain additive. Both
reset paths clear persistent force, and model retirement removes the component.

`DynamicBackend::validate_joint_effort` checks an individual torque without
changing pending commands. The setter uses it before replacing a value, so
unsupported joints and invalid scalars preserve both the old setting and queued
one-step input. Accumulation and combined world-wrench checks still occur when
commands are applied. Failure there makes the simulation terminal before native
stepping; this is not an atomic transaction across multiple controllers.

This is a programmatic Bevy control primitive, not the complete ApplyJointForce
system. A recognized model configuration now installs initial zero-valued
controllers and reset metadata; see [configuration](APPLY_JOINT_FORCE_CONFIGURATION.md).
Transport subscriptions and the original dynamic-parent/plane fixture remain
open. No original-system credit or performance improvement is claimed.

## Evidence

The public controls cover analytic inertia/sign, accumulation, normalized axes,
rotated offset-hinge pose/twist, combined world torque, both reset paths, joint
and body retirement, stale IDs, scalar and combined overflow, zero steps, native
refusal/retry and the explicit unsupported capability path. Existing assertions and
solver settings are unchanged. No original-test credit is added by these controls.

The historical `joint_effort.cc` generator used the pinned Gazebo DART plugin's
`SetForce`, then `ForwardStep` at 1 ms. Six positive/negative/zero force pulses
matched the then-active DART adapter's position and velocity within 1e-12.
The captured JSON retains its original source hash and upstream physics SHA.
The historical MuJoCo 3.11.0 observation used no actuators, with a free body's
six DOFs before the driven hinge; its six force pulses matched at 1e-12.

D33 cancelled those product backends. D34's expanded removal also deletes the
owned C++ generators and their compiler/SDK/probe recipes. Frozen `f6877006`
source and recorded provenance preserve the originals; no native rebuild, replay
or new DART/MuJoCo qualification is selected. Existing captured fixture bytes,
source-pin assertions, Rapier comparisons and tolerances remain unchanged.

The Rapier controls cover both solver representations, analytic world/fixed-parent
rates, rotated parent/child frames, scalar and shared-child overflow, world-wrench
combination, zero steps, capture/preparation/reset, foreign owners, joint/body
retirement and retained effort after unrelated retirement. The former temporary
Rapier Unsupported predicate was changed only after an independent fresh replay
approved the identical input, unchanged immediate-state/motion predicates and
added analytic 10.3125 rad/s result. Broader moving-parent probes remain private
failure evidence, not passing acceptance or an original-test mapping.

Rapier also matches the six existing DART C++ force-pulse velocities within
1e-12 for both solver representations. Its packaged fixture is byte-identical
to the recorded native oracle; retained tooling binds its historical source hash
and baseline and rejects a stale data copy. This
compares rates only: each engine retains its own position integration, and no
cross-engine position equivalence is inferred from this control.

Independent final review passed the whole 69-test Rapier suite, a final replay of
all ten new controls, the folded DART predicate, three fixture checks and six
fresh C++ plugin observations with native provenance checks. The normal staged
hook and exact hosted qualification remain required before acceptance.
