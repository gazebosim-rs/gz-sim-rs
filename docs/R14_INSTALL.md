<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Installed RGBD workflow

This guide accompanies the explicit R14 camera package. It does not add these
features to older published archives. R14 qualification and publication are
pending; use the manifest and checksum supplied with the actual candidate.

Use Ubuntu 24.04 x86_64, Python 3.11 or later and the runtime libraries listed by
the package. The camera route uses the maintained system lavapipe Vulkan ICD;
the launcher validates it and creates its owned private runtime. A compiler,
Gazebo SDK and source checkout are not required on the installed host.

Extract the archive into a new directory, preserving its complete prefix and
manifest. Set `preview_prefix` to that absolute extracted directory. Verify its
payload before launching:

```sh
"$preview_prefix/bin/gz-preview" verify
"$preview_prefix/bin/gz-preview" --partition r14-demo run \
  --http-port 8082 --ws-port 9014 --rgbd-output --xyzrgb-topic /r14/points
```

Use available ports without displacing other sessions. The command selects the
bundled `r14_rgbd.sdf`, starts paused and prints the complete browser URL. Keep
the launcher terminal open. In a second terminal, use the packaged controller:

```sh
"$preview_prefix/bin/gz-sim-control" --port 9014 status
"$preview_prefix/bin/gz-sim-control" --port 9014 play
"$preview_prefix/bin/gz-sim-control" --port 9014 pause
"$preview_prefix/bin/gz-sim-control" --port 9014 reset
```

Successful control replies describe committed state. A timeout leaves the
command outcome unknown; inspect `status` before issuing another command.
Reset restores the initial world and pauses it. Start Play again to reacquire.
Ctrl-C in this launcher's terminal requests retirement of its owned server and
worker; wait for actual completion. Manual demos have no session expiry.

An external upstream Zenoh subscriber connects to `tcp/127.0.0.1:7449` and uses
partition `r14-demo`. Canonical keys have the form
`@/r14-demo@/r14/rgb/image`. Subscribe to both image topics for RGBD capture, or
to the explicitly enabled cloud topic for cloud-driven paired capture:

| Topic | Canonical type | Payload |
|---|---|---|
| `/r14/rgb/image` | `gz.msgs.Image` | 64×64 RGB_INT8, stride192 |
| `/r14/depth/image` | `gz.msgs.Image` | 64×64 R_FLOAT32 axial metres, stride256 |
| `/r14/rgb/camera_info` | `gz.msgs.CameraInfo` | RGB calibration |
| `/r14/depth/camera_info` | `gz.msgs.CameraInfo` | Depth calibration |
| `/r14/points` | `gz.msgs.PointCloudPacked` | Organized XYZ+RGB, stride15, row960 |

Match the acquisition header and sequence across the images/cloud. Pixels are
registered at the same capture; independent Zenoh publications are separate
submissions. Info-only demand does not start a worker. Omit `--xyzrgb-topic` to
run paired images without cloud resources. `--camera-output` selects the older
independent camera mode and cannot be combined with `--rgbd-output`.

The browser shows the existing world and control surface. Perception payloads
are consumed over Zenoh; this increment adds no browser RGBD or cloud panel.
Camera-owned spawn/remove editing remains outside the selected admission.

For direct server use, supply the matching manifest-verified worker explicitly:

```sh
"$preview_prefix/bin/gz-sim-rs" "$preview_prefix/share/examples/r14_rgbd.sdf" \
  --server --physics-engine rapier \
  --camera-worker "$preview_prefix/bin/gz-render-worker" \
  --camera-rgbd-pair --camera-xyzrgb-topic /r14/points
```

The direct route requires the supported Vulkan, Zenoh and private-runtime
environment; use the installed launcher for automatic environment admission.
