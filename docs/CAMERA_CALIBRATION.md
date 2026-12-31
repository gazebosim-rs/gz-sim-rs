## M75: per-camera visibility

The existing 64 by 64 RGB/depth paths select visuals by nonzero visibility-flags
and camera-mask intersection. Low 28 bits plus the existing u32::MAX default are
supported; other reserved-bit values are refused. All world visuals and the
4,096-visual limit are validated before filtering. The generic snapshot path keeps
its strict default-visibility and box-only contract. Empty selected images are
real existing-background RGB [43, 44, 47]/+INF depth acquisitions under demand,
not no-demand shortcuts. The background is pinned Bevy default Source, with actual
whole-frame bytes still requiring qualification.
Calibration, canonical packet fields and independent cadence are unchanged;
camera metadata drift retires stale ownership and loaded reset restores masks
and visual flags. Native references are pinned source/test mappings, not a new
native renderer capture. [M75_DELIVERY.md](M75_DELIVERY.md) defines the bounded
scope and required actual software-worker/canonical-consumer proofs. Current
source is unqualified until the completed batch passes independent review and
consolidated mandatory checks; no image-equivalence or release claim is made.

Earlier checkpoints below retain their historical scope.

## M74: signed intrinsic skew

Finite signed K skew is admitted for the existing 64 by 64 RGB/depth camera
domain when its projection and sheared corners are representable. The pinned
native convention gives clip coefficient +2*s/width and optical coordinates
u=fx*X/Z-s*Y/Z+cx, v=fy*Y/Z+cy. Absent K keeps HFOV; absent P renders with K.
Explicit zero-translation P overrides render skew to zero. Both selected
calibrations remain validated before IO. Stereo translations remain refused.

CameraInfo retains the native publisher's zero K[1]/P[1] entries despite rendered
skew. This omission is derived from pinned CameraSensor::PopulateInfo source;
the old native wire capture used zero skew. Do not treat it as a new actual
nonzero-skew native capture. The retained skew35 CPU utility matrix supports the
projection math only. Actual software-worker/canonical-consumer controls are
required for this change; no native Ogre image or complete sensor parity is
claimed. [M74_DELIVERY.md](M74_DELIVERY.md) defines scope and acceptance.

Earlier checkpoints below retain their original scope.

## M73: separate intrinsic and projection matrices

The admitted 64 by 64 monocular domain now accepts explicit SDF lens projection
with finite positive p_fx/p_fy, finite p_cx/p_cy and zero tx/ty. K is selected from
present intrinsics or the unchanged HFOV fallback. Present P overrides rendering;
CameraInfo keeps the separately selected K and P. Absent P derives P=[K|0] and
preserves the existing request/message bytes. Both calibrations pass the current
representability check before IO. All existing skew/noise/distortion/pose and
camera-count bounds remain. [M73_DELIVERY.md](M73_DELIVERY.md) defines evidence
and acceptance. No stereo, native Ogre image parity or new protocol is claimed.

Pinned native CameraSensor::UpdateLensIntrinsicsAndProjection selects K then P;
PopulateInfo publishes them independently. DepthCameraSensor uses both methods.
The native code ignores rendering tx/ty, so this bounded phase refuses nonzero
translation. The old failed Ogre/Mesa helper remains failed and supplies no
runtime precedence result. Earlier records below retain their historical scope.

## M72 explicit-intrinsics development

The isolated M72 candidate selects explicit zero-skew K for supported 64 by 64
RGB/depth cameras when the SDF presence flag is set. Absent K retains HFOV
calibration; absent P is derived from selected K. Every explicit P remains
unsupported. Existing calibration representability, demand, ownership and reset
checks remain authoritative. See [M72_DELIVERY.md](M72_DELIVERY.md) for the bounded
scope and required new numerical, canonical, worker and lifecycle evidence.

The pinned native sources establish the chosen precedence contract. The old
Ogre/Mesa precedence helper failed and produced no runtime result. Existing CPU
projection and CameraInfo captures retain only their stated math/wire scope;
no native pixel or sensor parity is claimed. The historical investigation below
retains its original versions and evidence scope. M72 is not yet qualified.

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Bounded camera calibration investigation

The private calibration candidate accepts explicit finite `fx`, `fy`, `cx`,
`cy`, positive ordered clipping distances, and a bounded image size. It
rejects skew and projection translation rather than dropping them. Pixel
coordinates start at the upper left; optical axes are +X right, +Y down, +Z
forward. A Gazebo camera pose uses +X forward, +Y left, +Z up. Conversion
rebases the authoritative world translation in f64 before narrowing and applies
the distinct Bevy camera basis. Camera calibration does not add a sensor or an
update scheduler.

## Image sizes

A camera takes any size with sides up to 4,096 and at most 4,000,000 pixels
(`gz_sensors::supports_image_size`). A synchronized pair and its point cloud have
one size. A cloud with colors takes 15 bytes a pixel, so the default 16 MiB
message holds one of 1,118,000 pixels. Pixels cross from the worker as raw bytes
after their message, so a frame costs four bytes a pixel on the pipe. Version 10 of
the worker protocol introduced this: build the simulator and `gz-render-worker`
from the same source.

The pinned gz-sensors source at `8ddf4c17be8a434c51b51d5be7c866fb69aaa54f`
uses `CameraSensorUtil.cc` for its OpenGL projection. A native source probe
compiled that file with the pinned checkout's generated headers and the
canonical gz-math reference headers. At 640×480, fx=400, fy=450, cx=270,
cy=190, near=0.1 and far=100, it returned rows
`[1.25,0,0.15625,0]`, `[0,1.875,-0.20833333333333326,0]`,
`[0,0,-1.002002002002002,-0.20020020020020018]`, `[0,0,-1,0]`.
The historical generator was
`crates/gz-render-frame/tests/fixtures/native_projection.cc` in the frozen
`f6877006` source. D34's expanded source-removal instruction deletes the owned
C++ generator and its compiler/SDK recipe from this candidate. The recorded
matrices, source attribution and existing Rust numeric comparisons remain
unchanged. This retirement neither recaptures the data nor reports a new pass.

The matrix is compared after converting OpenGL depth [-1,1] to finite reverse
[1,0]; the implementation uses glam's maintained asymmetric frustum. Native
skew 35 changes the first row's second entry to 0.109375 and remains explicitly
unsupported here. The probe directly compiled pinned source and did not load a
native camera, renderer or sensor library; it is not an upstream image test.

The pinned `CameraIntrinsics` test expects focal length 866.23 within 0.3 for
1000×1000 with horizontal FOV 1.0472, and exact explicit values 866.23/500
and 900/501. The numerical controls retain those tolerances and values. Native
`CameraSensor.cc` reports projection Tx/Ty but ignores them when building the
render matrix; this slice rejects nonzero values instead of claiming stereo
semantics. The fixed Gazebo default-camera basis is also visible in the pinned
Ogre2 camera's -90° yaw and roll, and the original image fixture observes a
box at +X. No original sensor test is credited by the numerical controls.

An explicit in-process renderer control produces actual 64×64 Vulkan images on
llvmpipe for a +X-facing rebased camera, an offset principal point, and finite
near/far clipping. It also verifies rejected updates preserve the previous frame
and that legacy fixed-camera snapshots still work. This is a software-adapter
control, not an upstream camera image port or physical GPU qualification.
The private protocol v2 candidate adds an atomic calibrated scene request. The
client requires the exact version advertised by the worker in Ready. A v2 client
rejects a v1 worker, and the existing v1 client rejects a v2 worker; deployed
client and worker pairs must upgrade together. A direct protocol user must check
Ready before sending requests. Existing 64×64 default-camera Snapshot requests remain
available in v2. Calibration and world pose are validated before mutation, and
unsupported skew or projection translation returns InvalidSnapshot. A real
same-graph worker test on llvmpipe verifies shifted pixels, the request stamp,
finite far clipping, and that rejected skew, dimensions and pose leave the
prior rendered image intact. A separate same-graph control extracts canonical
ECS visual geometry, combines it with an explicit camera request, and checks
the shifted rendered pixel and committed stamp. These tests are not physical-GPU
or native sensor image qualifications.

The scene can retain a complete SDF camera sensor as data and share it with the
reset blueprint. Camera reset entries are stored separately by stable ID; a
scene without cameras allocates no camera-entry heap. Its bounded admission
requires an [image size](#image-sizes) in the limits, RGB pixels, four-sample
anti-aliasing, finite supported HFOV and clips, identity nested camera pose,
and absent explicit intrinsics and projection. Triggering, saving, noise with a
mean or deviation, distortion, unsupported visibility and other sensor effects are rejected.
For the ordinary camera type, nondefault wide-angle lens mapping metadata is
retained but not applied: pinned `CameraSensor.cc` reads the lens K/P fields,
while the separate `WideAngleCameraSensor.cc` consumes the mapping type and
coefficients. Wide-angle camera sensor types remain unsupported.
An explicit `extract_camera` request derives the calibrated camera from the
sensor's canonical world pose and the committed epoch and time; loading alone
does not start a camera system, worker or endpoint. A same-graph software Vulkan
control renders a box from this parsed SDF data. Native SDFormat confirms the
fixture's lens presence and inherited pose; this is not native image parity.

The attempted native Ogre camera precedence control could not initialize its
graphics stack: the installed plugin mixed Ogre versions, and a coherent
diagnostic relink subsequently faulted in Mesa/Gallium device initialization.
No native K/P result was obtained. Variable resolution, explicit K/P lens
matrices, sensor scheduling, RGB and camera-info publication, image timing,
demand activation, distortion and depth remain separate requirements. Full
coverage, independent review, staged and hosted gates remain pending.
