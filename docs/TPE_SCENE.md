# TPE loaded-world slice

> **Current D34 boundary:** Owned C++ source and dedicated C++ build, SDK,
> provisioning and capture infrastructure are retired. Native C++ scenarios,
> generator paths and rebuild requirements below describe historical evidence,
> not runnable instructions or current qualification requirements. Preserve the
> captured data, provenance and Rust/wire assertions under the
> [wire contract](WIRE_INTEROPERABILITY.md).

`load_world` retains Rapier as its default. `load_world_with_engine` accepts
PhysicsEngine::Tpe, and the headless CLI exposes `--physics-engine tpe`.
The loader currently accepts top-level, unjointed models with centered box/sphere/cylinder
collisions. Nested TPE models fail explicitly. The existing plugin, surface,
fluid-added-mass, frame, IMU configuration and source-validation guards remain.

The selected TPE path is kinematic. Gravity does not accelerate bodies; mass and
inertia do not affect motion. Gravity still supplies IMU specific force. Collision
shapes supply model-level overlap points through [TPE_CONTACTS.md](TPE_CONTACTS.md).
No collision response, joint or force effect is implied. Supported world-velocity
commands are described in [PHYSICS_INPUTS.md](PHYSICS_INPUTS.md). Full TPE
capabilities, native test parity and the complete headless P2 milestone remain open.

Bevy owns a validated Motion component on each model. Direct child links retain
fixed local poses; committed model motion composes those frames before shared
attachment, local-pose and IMU observation systems run. No native World/Entity
class hierarchy or second body registry is ported. Direct model state replacement
is a low-level Rust operation with constructor reset semantics; it is not a Gazebo
world-velocity command. Confirmed D23 keeps static models immobile, including
models without contact geometry. Loaded fixed Motion retains its policy through
core and reconstructed reset, independently of ModelBounds. Static bounds also
freeze ordinary low-level Motion. Paused physics phases clear stored fixed-body
velocities without changing pose bits. Rotated model/link commands honor world
axes; fixed-body commands remain rejected before mutation. See
[TPE_POLICY.md](TPE_POLICY.md) for native differences and assertion dispositions.

Pinned World::Step updates top-level models and direct child link-local motion.
This slice implements zero link-local velocities. The native plugin reports model
velocity for that case, without adding angular-velocity cross link-offset terms.
Do not substitute a rigid-body offset-velocity formula silently. Independent link
motion and nested-model behavior need their own reference evidence.

Model-subtree removal validates the selected engine and TPE bindings before Bevy
retires descendants and identities. The immutable loaded-scene blueprint retains
Motion constructor state and a world-specific owner token. Reset preflight rejects
missing/foreign/both-engine ownership and unsupported runtime physics bindings
before mutation. Successful loaded reset restores original public IDs, poses,
Motion, sensors and epochs through the existing transaction. Core time reset only
restores surviving Motion components. Existing terminal-fault boundaries apply.

The seventh actual C++ transport scenario runs against the selected TPE world.
It checks an exactly stationary model, 9.81 m/s² IMU specific force, clock/pose
messages, controls, deferred removal, original-ID restoration, sampled reconnect,
a second live reset and restarted sequence/epoch behavior. The six existing Rapier
scenarios retain their assertions and tolerances.

The supplementary native generator tests/native_tpe_scene.cc runs the freshly
built pinned TPE World/Model/Link library for 100 × 1 ms steps, with a rotated model
and offset/rotated link, both stationary and moving. Its two rows are retained in
planning/reference/tpe-scene-motion.json with source, generator, binary and linked
library hashes. Rust compares them at 1e-12 and separately checks analytic poses,
IMU frames, reset and velocities. This is a direct model-motion reference, not a
full native gz-sim/SDF/transport run. Installed dependencies remain qualified.

The stored compile command and hashes identify the historical capture; the
retired generator, C++ headers and TPE SDK are not current build or publication
requirements. The [original guide](https://github.com/gazebosim-rs/gz-sim-rs/blob/8d29774eeaa89d8f923e184de52f758cb78c06bd/docs/TPE_SCENE.md)
preserves those former instructions. Captured motion data, numerical tolerances
and retained Rust/wire regressions remain unchanged. Independent source review,
strict staged checks and hosted CI remain required. Cancelled C++ checks receive
no passing credit, and no scene-level speedup is claimed.
