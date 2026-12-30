<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R6 consumer integration: bounded URDF trees

This candidate pins the qualified SDFormat producer
[`9d9c8bb1efedc13d0676bf3a078be3374218d1d5`](https://github.com/gazebosim-rs/sdformat-rs/commit/9d9c8bb1efedc13d0676bf3a078be3374218d1d5),
published on Main after its full local gate, independent retained-data review,
[exact hosted CI](https://github.com/gazebosim-rs/sdformat-rs/actions/runs/48478517321)
and independent official audit. The complete producer delta from the prior
`82c35f2` pin was reviewed alongside these consumer guards and regressions.
Simulator qualification remains pending; the producer's results do not qualify
this consumer. Frozen 1.0 and earlier qualification evidence remain unchanged.

The existing explicit `load_urdf_world` / `load_urdf_world_with_runtime` and CLI
`--urdf` routes remain the only URDF entry points. The producer pinned
here admitted 1..32 links and N-1 continuous joints in one rooted connected acyclic
tree; [the URDF guide](R3_URDF_LOADING.md) says what is admitted now. Scene still
applies its normal backend, inertia, primitive geometry, pose, joint-limit and
joint-dynamics guards. Rapier and local multi-fidelity can load the selected
centered primitive trees. TPE still refuses joints; GPU URDF remains refused.
Ordinary SDF and include resolution never infer URDF conversion. No mesh,
package-URI, network, plugin, DVL or new joint implementation is added.

```sh
gz-sim-rs robot.urdf --urdf --physics-engine rapier --iterations 100
gz-sim-rs robot.urdf --urdf --physics-engine rapier --server --web-viewer 19014
```

Use an unused port and preserve existing demos. The server starts paused and
uses the existing controls and loaded-world reset. Manual demos have no automatic
session expiry and remain running until the owner confirms stop.

Adopting the producer changes more than its tree importer. A typed
`Surface.bounce` group that states a restitution is refused before backend
construction, also when combined with otherwise supported isotropic friction.
Beside friction that the engine accepts, one with a coefficient of zero, the
default, loads as an omitted group.
The recursive guard covers nested models. Clone-template preparation also
refuses caller-supplied restitution independently of backend or source marker,
and the friction helper cannot credit it as a supported isotropic material.
There is no new restitution behavior or interpretation of the threshold field.
The public Surface construction audit found no owned SDFormat struct literal
needing an added field; unrelated physics structs named Surface are unchanged.

The translated unrotated capsule regression compares automatic inertia with an
explicit inertial using values from the retained producer
`tests/auto_capsule_translation_native.json`, case `old_translated_closed`.
The copied IEEE-754 constants identify its preexisting mass and inertia evidence;
no reference capture or fixture regeneration is selected. The test retains the
producer's four-ULP typed-value bound and compares actual mass/torque response and
loaded reset on the existing local multi-fidelity offset-COM path. Explicit
schema-default Euler pose attributes use the same path. Ordinary Rapier and TPE
still refuse the offset collision pose.

An empty include `experimental:params` remains a no-op. Included custom sensors
retain the includer's source URI, line and column, while existing link metadata
retains the resolved model URI. Normal scene admission still refuses the custom
family before constructing runtime resources. The parser's added capability is
not a sensor implementation.

Regression source covers root-last/reordered declarations, a runnable four-link
branch with noncommuting joint transforms and a local visual offset, 32-link
chain construction, normalized axes, advancing clocks/joint samples, public IDs,
removal/reset, real CLI selection and backend refusals. Bounce, typed template,
include provenance and capsule equivalence controls cover the complete producer
base delta. The rich parser-only producer fixture intentionally contains metadata
that existing simulator guards reject and is not relabeled as a runnable robot.

The reviewed consumer delta is integrated with the first wave, scalar-camera
changes and CPU/viewer installation. The maintained staged hook, strict coverage,
exact hosted qualification and retained/official audits still precede simulator
acceptance.
