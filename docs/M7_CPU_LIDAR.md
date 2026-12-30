<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# M7: bounded planar CPU lidar

M7 is accepted and published at simulator `9a652063` and viewer `19be842d` after
required local checks, exact hosted CI and independent source/local/official and
actual browser evidence reviews. See [M7 acceptance](M7_ACCEPTANCE.md) for exact
scope, counters and retention limits. Later work remains in bounded D30 phases.

One loaded SDF `lidar` (`ray` alias) uses the existing scheduler and Rapier's
maintained shape ray casts. The admitted ideal domain is 2–128 inclusive,
strictly increasing horizontal angles spanning no more than one turn, horizontal
resolution 1, one zero-angle vertical layer, finite ordered ranges with
0 <= minimum < maximum, nonnegative finite range-resolution metadata, default
no-noise configuration and the full visibility mask. Multilayer,
interpolated, noisy, multiple-lidar and, for a `lidar`, filtered-visibility
inputs are refused.
Other physics backends explicitly refuse this delivery's sensor admission.

Directions are local XY, zero along +X; angles are radians and distances metres.
Each query uses the actual committed sensor world pose, excludes only its parent
rigid body, and includes admitted primitive and mesh collision geometry.
Queries neither step physics nor update a collision cache. Returns remain
continuous; range resolution does not imply invented quantization. Hits below
minimum clip to minimum. No hit through maximum is positive infinity. A
canonical scan carries each hit collision's `<laser_retro>` as its intensity, or
zero, without a reflectivity model. The value passes through unchanged, where
native rendering limits it to 0 to 2000. A `<laser_retro>` on a visual has no
effect on a `lidar`. Where two collisions meet a beam at the same distance, the link loaded
first answers.

## Rays that meet visuals

A `gpu_lidar` (`gpu_ray` alias) publishes the same scan, and no point cloud, but
its rays meet visuals and not collisions. It reads what upstream's renderer draws:

- Only the front of a face is met. A beam that starts inside a visual leaves it
  unseen, a `<plane>` is seen from the side of its normal and over its `<size>`,
  and a mesh triangle from the side it winds counterclockwise.
- The sensor's own link and model block its beams, as any visual does.
- A visual nearer than the minimum reads negative infinity. One nearer than the
  near plane of the cube that upstream renders, `minimum / √3` along the closest
  sensor axis, is not drawn, so the beam reads what stands behind it.
- Intensity is the visual's `<laser_retro>` limited to 0 to 2000, or zero.
- A visual is met if its `<visibility_flags>` share a bit with the sensor's
  `<visibility_mask>`. Transparent visuals are met too.

Boxes, spheres, ellipsoids, cylinders, capsules, cones, planes and STL, OBJ and
glTF meshes can be met. A world with a `gpu_lidar` reads its visual meshes as it
loads, and refuses to load with a visual of another geometry or a mesh it cannot
read. A model created while it runs is refused for the same reasons, or for a
mesh with a `model://` or `package://` URI. Curved shapes are smooth, where
upstream draws them as triangles.

Materials are not read. Upstream draws both sides of a textured `<double_sided>`
visual, and here only its front is met.

## Acquisition and output

A loaded sensor installs its own PostStep/reset callbacks. An absent family owns
no lidar callbacks, interests or scan buffers. Explicit empty transport/viewer
interest performs no queries and clears stale samples. Standalone Simulation
callers can restore local acquisition with `clear_lidar_interest`. Acquisition
uses simulation cadence and time; paused ticks do not acquire. Reset restores
original configuration and identities, clears samples and restarts cadence in a
new local epoch; canonical schema fields do not invent an epoch field. Removing
the final configured sensor retires callbacks and interest storage.

Canonical LaserScan output and the CLI measured-scan bridge are connected in
the complete Source batch; see `LIDAR_SERVER_OUTPUT.md` for bounded IO ownership. The bridge admits exactly one opt-in query
`scan=1`, atomically captures each committed Scene with its bounded scan envelope,
sends that Scene before its scan, and
coalesces latest measured data at viewer cadence. Default clients receive no
scan messages and allocate no measured scan payload. The viewer accepts 128 beams,
so a denser scan is thinned to evenly spaced measured beams. Disconnect clears viewer
demand; canonical Zenoh demand remains independent. Acquisition timestamps and
poses remain those of the sample, never interpolated to the later Scene time.
World geometry and public IDs remain unchanged.

The committed fixture is the accepted runnable static-wall demonstration:
`cargo run -p gz-sim-cli --no-default-features -- examples/m7_planar_lidar.sdf --server --run --web-viewer 9007`.
Connect the M7 viewer with `ws://127.0.0.1:9007/?scan=1`; it draws only real measured
returns. Near clipping, misses and unsupported domains remain explicit rather
than drawing fabricated maximum-range endpoints. Actual runtime/browser and required local/hosted evidence passed; the acceptance
record distinguishes numerical/wire proofs from browser image observations.
The viewer's separate `scan=1` channel preserves scene geometry and public IDs;
its exact bounded contract is documented in gzweb-rs `docs/M7_LIDAR_PREVIEW.md`.
No accepted M1–M6 manual qualification was repeated. M7 implementation, regression
sources, docs and independent source review preceded the consolidated checks;
real reported failures were batched and independently reviewed before affected
mandatory reruns. Retained assertions, timeouts and quality gates are unchanged.

The Source admission update preserves every retained input and negative assertion.
Exactly three existing Rapier CPU cases change from rejection to explicit measured
positives: one 16-beam typed sensor and the two 2-beam lidar/ray aliases. A shared
same-input helper additionally proves source metadata, real geometric misses,
identity/frame/pose/cadence, no-demand, pause, reset and teardown. Seven
unsupported-engine rows retain their original exact `non-IMU sensors` diagnostic;
Wrong-wrapper/parser negatives remain unchanged. This scoped
transition was independently reviewed before application, before execution.
