<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Mesh and plane camera sensing

[Halyard child 002](https://halyard-ai.com/natekoenig/GazeboRS/milestones/3)
qualifies the mesh and plane camera implementation already merged through PR #107
(`72a0232f`) and PR #108 (`34cfaa0a`). It does not reimplement those changes or claim
all asset or rendering contracts are complete. Issues 23, 24 and 28 share one PR.

## Admitted contract

Local OBJ triangle visuals with nonuniform scale and SDF semantic transforms,
and finite, front-facing SDF planes, flow through scene extraction, the existing
worker protocol and the actual GPU image attachment/readback. An independently
authored ray/triangle and ray/finite-plane oracle determines the nearest visible
surface. Check RGB, depth and RGBD observations at interior foreground, background
and outside-plane pixels. Depth is axial camera distance in metres; preserve the
existing `1e-4` metre precision bound. Avoid silhouette-edge pixels where raster
coverage is inherently discrete. This is an image-geometry contract, not browser
material parity or a claim about physical collision geometry.

Reset must restore the same authored scene observations with current-epoch image
headers, without publishing buffered pre-reset captures. Explicit worker shutdown
must reap the owned child processes. Preserve existing missing-resource, invalid
geometry, camera calibration, demand and lifecycle regressions.

Resource ownership matters: URI/scale/submesh extraction is validated before
submission, while mesh file parsing belongs to the existing worker's asset loader.
Malformed file rejection must precede accepting a new frame; this child does not
introduce a second pre-submission file loader or claim such a preflight exists.

## Reusable example and oracle

Keep `examples/mesh_plane_camera.sdf` beside `mesh_plane_camera.obj`. For an
already-built RGB-enabled CLI and its matching worker, use the existing
[automatic camera setup](AUTOMATIC_CAMERA.md):

```sh
GZ_PARTITION=mesh-plane target/debug/gz-sim-rs examples/mesh_plane_camera.sdf \
  --server --run --camera-worker "$(pwd)/target/debug/gz-render-worker"
```

The default RGBD topics are `/mesh_plane/image`, `/mesh_plane/depth_image` and
`/mesh_plane/info`, with frame ID `mesh_plane_frame`. Image demand activates the
worker. With no world lights, this example uses the retained unlit RGB clear
color `[43,44,47]`; a no-hit depth sample is positive infinity. Configuring lit
scene backgrounds is outside this child. The fixture is 64×64 with focal lengths 32 pixels and principal point (32, 32).
It shares a world translation (1, 2, 3) and yaw π/2 between camera and geometry. In the
camera frame, the green triangle lies at axial distance 2 m before a red finite
plane at 4 m; their local yaws are 0.15 and 0.2 radians. The triangle's OBJ Y/Z scale
is 2/0.5 and its authored projected corners are(-0.6,-0.4),(0,0.7),(0.6,-0.4).

For pixel (row, column), the camera ray is
`(1, -(column+0.5-32)/32, -(row+0.5-32)/32)`. Intersect it with each authored
rotated face, enforce the triangle/rectangle interior and choose the nearest
positive hit. The regression checks foreground (32, 32), exposed plane (24, 24) and
background (4, 4), plus additional interior points. The example is also exercised
as separate RGB and depth cameras by changing only its sensor type/topic in the
regression. Canonical image dimensions, encoding, frame ID, sequence and timestamps
are checked as well as geometry and reset payload equality.

## Boundaries and successors

Textures and flat material support belong to children 006/008; lighting to 003;
camera capacity to 004; RGBD clip variants to 005; resource limits to 007; world edits
to 009; named submeshes/recentering to 035. Existing implementations remain preserved,
but this child does not qualify those broader families. See the
[source baseline](PORT_BASELINE.md) for retained limitations and Halyard routes.

## Qualification and release

Complete the regression/example/documentation batch and independent source review
before one consolidated required check cycle. Reuse valid unchanged evidence and
compatible caches through maintained procedures, without substituting predecessor
checks for new assertions. Record actual setup, build, test, CI, audit and retry
time; the 45-minute goal is not permission to weaken checks.

This is stacked on baseline PR #124. On 2026-12-31 the owner approved the first
child's browser exception: WAIVED BY OWNER and UNVERIFIED for H1 only. Both
children are selected for one v2.7.0 release after normal Main integration.
H2 does not change browser behavior; its installed RGBD geometry/reset/shutdown
proof satisfies the scoped application contract without claiming a browser pass.
Main OBJ materials and Collada support are preserved in the integration candidate. Keep each child in one PR; preserve original failed
evidence, Fuel, pending worktrees and the persistent demo. Publication requires
normal hooks, strict coverage, exact hosted checks, independent audits, applicable
installed application proof, resolved dependencies and fresh authoritative Main
containment through the maintained release admission. No earlier browser waiver
transfers. This document defines acceptance; it is not a passing receipt.
