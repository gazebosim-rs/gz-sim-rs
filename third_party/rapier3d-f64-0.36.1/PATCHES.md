<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Local changes to Rapier 0.36.1

The reviewed import at `67b3830` contains the published `rapier3d-f64` 0.36.1 package. Its crate archive has SHA-256 `f4588855e9c5451702147b5c6ddff4d93887f1e59c9504b6ac3571818f6ec3d2`. The workspace supplies the Apache-2.0 license alongside the source.

The package is named `gz-rapier3d-f64` so that consumers get this copy without `[patch]`; the library is still `rapier3d_f64`. `rustfmt.toml` keeps the upstream formatting.

Gazebo opts a bounded prismatic joint into a coupled solve for a single loaded, frictionless contact point. The joint can brace at either stop and release when the load reverses. The coverage report describes the eligibility checks, analytical comparisons and fallback cases. [Solver measurements and qualification](../../docs/measurements/local-manipulation/powered-slider-native.md)

A bounded reduced prismatic link can also carry a pad normal stiffness in N/m. The adapter keeps this authored value in the existing joint user-data field for reconstruction. Two coated links compress in series. Each native contact manifold shares its spring stiffness and viscous damping equally among its solver points. For a point with normal effective mass `m`, total pad stiffness `k`, damping ratio `ζ` and `n` points, the row uses stiffness `k/n` and damping `2ζ√(km)/n`. The normal row retains its implicit spring and damper through velocity relaxation. Translating flat faces with four equivalent rows thereby match the one-point transient under the same drive. A four-corner box face keeps four material sites as unloaded corners leave the predictive solver set. This preserves each bearing corner’s share while the jaw rocks onto an edge. For frictionless face–vertex pairs the solver places the normal reaction on the current vertex’s line of action and reports the same applied lever. A retained witness sliding across the opposite plane therefore cannot move the moment arm. These rules use the two actual collision shapes and exclude user-modified contact sets. [Tilted pad and hook controls](../../crates/gz-physics-rapier/tests/private/tilted_pad.rs). Uncoated pairs use the existing Rapier contact coefficients. The [pad regressions](../../crates/gz-physics-rapier/tests/slider_pad_stiffness.rs) measure point and face compression, transient response and free approach, and the [travel regressions](../../crates/gz-sim-scene/tests/reduced_slider_travel.rs) check first-impact impulses at a seated stop.

From the repository root, inspect the Rust patch with the following command.

```sh
git diff 67b3830 HEAD -- third_party/rapier3d-f64-0.36.1/src
```

An isolated, freely translating CCD sphere can strike a fixed box at a rounded
configuration-space edge. For a cold, separated contact, the narrow phase checks
the swept path and uses the box witness and radial sphere normal at first touch.
Each side retains its own force application point. The qualified scenario,
controls and timing are in the [fast obstacle measurements](../../docs/measurements/local-manipulation/fast-obstacle-course.md).

Mounted robots use the island manager to sleep and wake a complete connected
group, including its internal speed-limit reference bodies. The read-only
eligibility check rejects incomplete groups and follows the current joint and
contact edges when an earlier removal has left a split pending. Committing a
verified group resolves that split, removes the group from the active solver
set, and updates Rapier's sleep and cache records. The caller can also monitor
speculative contact pairs across proven clear gaps. A read-only graph check
verifies that every crossing edge is an explicitly listed rigid prediction
with positive separation and zero impulse. The handoff retires these rows,
updates their solver caches and splits the island before sleeping the robot.
Independent bodies and their loaded contacts retain their native ownership.
[Serial arm tests and 10,000-cycle measurements](../../docs/measurements/local-manipulation/serial-switch-soak.md)

The local foot reaction recorder can request the applied linear friction
resultant of a grouped rigid constraint. Writeback stores it on the first
active slot of the chunk and zeroes the remaining reporting slots. Summing
the selected points gives the force impulse on that manifold exactly once.
The solver still uses its separate warm-start fields. Recording defaults
off, and its configuration is omitted from serialized integration parameters.

R15 adds a default-off observation of selected rigid impulse-joint reactions.
The staged scalar and SIMD joint builders retain the child COM used to construct
that substep's rows. After the biased solve and velocity relaxation, the observer
sums each actual orthogonalized row's final applied impulse once, including an
applied warm-start seed. It shifts the resulting child COM moment to the caller's
fixed world reference before accumulating across native substeps. SIMD padding
is counted once per real joint. No solver coefficient, physical input, iteration,
cache seed, velocity or pose is changed. Observation fields are omitted from
serialized state; the generation-checked observer setter does not invalidate
physical joint assembly. With recording disabled there is no observer traversal,
extra synchronization or heap buffer. The simulator admits only one ideal,
unactuated, unlimited world-mounted revolute and validates a complete interval;
this is not a general multibody or contact wrench interface.
[Implementation and retained Rust controls](../../crates/gz-physics-rapier/src/joints/reaction.rs)

A joint motor can have a dead band. Within `JointMotor::dead_band` of its target
velocity it does nothing, and outside it brings the velocity back to the band's edge
in one solver row. A zero target makes that a speed limit. The default of zero leaves
every row as it was. The 2D wide rows ignore the field.
[The robot speed limits](../../crates/gz-physics-rapier/src/joints/brakes.rs) use it.

`Collider::set_part_friction` gives each part of a compound shape its own friction.
The narrow phase looks it up by the manifold's subshape and does not cluster the
contacts of such a collider. Without it, contacts are generated as before. The
field is not serialized.
[Links with mixed friction](../../crates/gz-physics-rapier/src/compound.rs) use it.
`Collider::set_support_stiffness` makes the contacts of a collider with fixed bodies
stiffer by a factor. Their ERP stays, so an overlap is resolved no faster, and their CFM
coefficient does not fall below 0.05, where heavy assemblies on light bodies become
unstable. Rapier derives the stiffness from the
effective mass of the touching body alone, which is too soft for a light body that
bears a heavy one through a joint. The default of one leaves the coefficients as they
were. Contacts that involve a multibody ignore it, as their effective mass already
covers the whole assembly.
[Drive wheels](../../crates/gz-physics-rapier/src/compound.rs) use it.
