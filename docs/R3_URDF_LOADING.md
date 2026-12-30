<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R3: explicit URDF robot loading

R3 added an opt-in input path using the `sdformat-rs` importer. Includes
are not converted.

Owned files are the focused scene URDF module and reexports, CLI input dispatch,
URDF scene/CLI regressions and fixtures, and this guide. Root owns shared release
plans, support records and integration. Test source covers an admitted primitive
body, continuous-joint frames, gravity/step/reset, strict importer and backend
refusals, resource non-access and explicit CLI selection. No checks run while the
implementation/review batch is incomplete.

The regression sources are `gz-sim-scene/tests/urdf_loading.rs` (CPU motion and
reset/identity/removal, continuous-joint frames and step override, backend/runtime
guards, malformed/resource/topology refusal and unchanged SDF admission) and
`gz-sim-cli/tests/private/urdf_loading.rs` (real executable opt-in, articulated
motion, file bounds and incompatible modes). The existing `sdf486_admission`
default-SDF/include refusal assertions remain unchanged. Expected acceptance
evidence is the normal maintained hook/strict coverage and exact hosted plus
retained/official checks for Root's fully integrated candidate, not an inherited
1.0 result. No check result is claimed by this source preparation.

```sh
gz-sim-rs robot.urdf --urdf --physics-engine rapier --iterations 100
gz-sim-rs robot.urdf --urdf --physics-engine rapier --server --web-viewer 19014
```

Choose unused ports; do not stop an existing demo. The ordinary viewer server
starts paused and existing controls/reset apply. The separate gzweb-rs frontend
is unchanged. Manual demos remain running until the owner confirms stop.

The importer accepts a robot with any tree of links on continuous, revolute, prismatic
and fixed joints, with sphere, box, cylinder and mesh shapes and `<gazebo>` extensions.
The [sdformat-rs guide](https://github.com/gazebosim-rs/sdformat-rs/blob/main/docs/URDF_ROBOTS.md)
lists what it converts, merges and refuses. The resulting model is
placed into the requested `--world` (default `default`). Omitted gravity and step
use the normal SDF defaults; `--step-ns` retains its existing override. Existing
Rapier, local multi-fidelity and TPE admission still decides whether that imported
model can execute. In particular, TPE rejects joints, and Rapier and multi-fidelity
still reject unimplemented joint limit/dynamics metadata, such as the effort and
velocity limits that URDF requires of a revolute or prismatic joint, where nothing
drives the joint. A `dampingFactor` is ignored, as upstream's simulator does. GPU input
is excluded.

URDF parsing/conversion does no filesystem or network IO. Meshes stay URIs.
The scene finds those with a `package://` or `model://` URI on the resource paths, and
refuses relative and `file://` ones, as the converted robot has no directory of its own.
Unknown elements, floating and planar joints and invalid numbers are rejected by the
importer. The CLI's existing bounded local-file read still applies. Import errors
identify the original input; errors from the normal scene path identify `generated:urdf-to-sdf:<original source>`.

The explicit scene APIs are `load_urdf_world` and
`load_urdf_world_with_runtime`. Existing `load_world_*` APIs remain SDF-only,
including their refusal of URDF returned by an SDF include resolver. Omitting
`--urdf` does not detect or convert a robot based on its extension. URDF input
does not enable `--web-lifecycle` template editing or recording in this slice;
replay remains a separate input mode. No physical oracle or tolerance changes.
