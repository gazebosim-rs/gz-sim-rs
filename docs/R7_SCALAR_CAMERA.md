<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R7: scalar 320 by 240 RGB and metric depth

Since then, scalar cameras and independent pairs take any size; see
[image sizes](CAMERA_CALIBRATION.md#image-sizes). This page records R7 as it was.

This source candidate adds exactly one scalar target, 320 by 240, alongside the
retained 64 by 64 target. It does not change the frozen 1.0 release. Source
implementation and regression declarations do not establish qualification.

Configure one loaded SDF camera or depth_camera using its existing image fields:

```xml
<image><width>320</width><height>240</height><anti_aliasing>4</anti_aliasing></image>
```

Keep the existing supported input format/default, lens, clip, visibility and
sensor configuration. Depth kind selects R_FLOAT32 output; an unsupported SDF
floating-point input format does not enable it. There is no new CLI switch,
renderer, transport or dependency. Ordinary scene loading, including TPE, admits
the default `<camera><image/><clip/></camera>` as 320 by 240 camera metadata;
320 by 241 remains unsupported. That metadata survives stepping and reset but
does not activate capture or require a worker. Actual rendered output still
requires the existing optional `rgb-camera` simulator feature and separately
built matching `gz-render-worker`. The
CPU-only release archive does not acquire a camera worker through this change.

All RGB, depth and mixed pairs remain exactly 64 by 64. Larger loaded pairs fail
before world construction; explicit pair preparation also validates both targets
before declarations or worker setup. Arbitrary sizes, 640 by 480, larger arrays,
registered RGBD, point clouds and stereo are outside R7. Existing 64 by 64 APIs,
default renderer targets, calibrated geometry and pixel assertions remain.

## Wire and calibration

The existing private length-prefixed JSON worker protocol advances to version 8.
Requests keep the 128 KiB limit; replies have a fixed 2 MiB limit. Legacy Frame
and DepthFrame still mean exactly 64 by 64 with their original byte counts.
SizedFrame and SizedDepthFrame carry explicit width and height and admit only
320 by 240 with exactly 307,200 bytes. Depth words remain little-endian binary32
optical-forward axial metres, finite positive values or positive infinity for
background/far clipping. NaN, zero, negative values and partial words fail.
A version-7 worker fails the handshake; there is no silent fallback.

The client binds capture request, acquisition stamp, kind and target dimensions
to the accepted snapshot. A valid frame of another size cannot acknowledge that
capture. Replacement, cancellation, Busy, reset and worker retirement retain the
existing one-slot ownership rules. A cancelled readback holds its slot until
retirement; changing targets does not turn its stale pixels into a new frame.

Canonical gz.msgs.Image uses RGB_INT8 with stride 960 and 230,400 bytes, or
R_FLOAT32 with stride 1,280 and 307,200 bytes. CameraInfo reports the selected
width and height. Image and Info retain acquisition timestamps, frame IDs,
sequence rules and canonical type attachments. Existing size-specific message
builders preserve their 64 by 64 output; new dimension-aware builders accept
only the two presets. Caller-configured protobuf publication limits still apply.

The existing f64 calibration selects intrinsics and projection before narrowing
the render transform. A horizontal pi/2 field of view at 320 by 240 gives focal
lengths 160 and principal point (160,120). Explicit K/P precedence, rendering
skew, metadata projection offsets and native CameraInfo skew omissions are
unchanged. Metric-depth near-plane rejection and the retained 1e-4 metre
reference tolerance remain. Both admitted widths produce four-byte rows aligned
to 256 bytes; unsupported widths never reach the depth-copy allocator.

## Regression and resource scope

Focused Source controls cover worst-case JSON size, exact byte counts and
invalid dimensions/depth; rejected old worker versions and a right-kind wrong-size
peer; real 320 RGB foreground/background silhouettes and every metric-depth
pixel against separately declared box faces; 320 to 64 to 320 replacement;
canonical RGB/depth/Info delivery, info-only laziness, Busy while physics advances,
reset cancellation of completed pixels, and larger-pair refusal. Existing paired
camera controls and 64 by 64 numerical/byte assertions remain required. Non-square
FOV and explicit intrinsic/projection/skew/offset controls exercise the existing
calibration path. No C++ build or new native reference capture is selected.

320 by 240 has 18.75 times as many pixels as 64 by 64. A raw RGBA/depth frame is
300 KiB; its worst-case JSON byte array is 1,228,801 bytes plus the bounded frame
envelope. GPU color/depth/MSAA attachments, staging, mapped readbacks, parsed JSON
and encoded protobuf copies add memory beyond that payload. The worker still has
one capture slot and bounded queues. This is no frame-rate or memory-fit promise.
The real-worker regression records capture wall time and the owned worker's
resident high-water observation; actual supported lavapipe measurements and
physics independence must be assessed under maintained resource/fault guards.

R7 is based on c929f5bb01693e3d0b28819279905a1415788517. Complete independent
whole-batch Source review before the consolidated required hook, strict coverage,
real image/depth controls, exact hosted CI and independent audits. No tests,
builds, lint or runtime captures were run during source preparation.
