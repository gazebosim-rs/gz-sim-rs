<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# R14 repeatable perception example

Follow INSTALL.md to verify and launch the bundled `r14_rgbd.sdf` with
`--rgbd-output --xyzrgb-topic /r14/points`. Subscribe over upstream Zenoh before
Play. The scene contains a static red one-metre cube centered four metres along
the sensor's +X axis. The front face is at3.5m; pixels outside its silhouette
have positive-infinity depth. Both cameras use focal lengths32 and principal
point(32,32). The example needs no downloaded models or Fuel assets.

Observe a matching RGB/depth/cloud acquisition, Pause and confirm that the
simulation clock stays stationary. Reset, verify the paused initial scene, then
Play and observe a fresh sequence beginning at zero. Camera wire headers expose
acquisition time/sequence/frame; they do not carry a world epoch. Drain or replace
consumer queues when comparing samples across reset.

The Rust external-wire regression `crates/gz-sim-cli/tests/r14_rgbd.rs` exercises
the real CLI and matching worker, checks all4,096 XYZ/RGB slots, calibration and
common headers, finite stepping/pause/reset and actual worker retirement. It can
also target a relocated prefix with `GZ_R14_INSTALLED_PREFIX`. This is a
qualification interface, not a claim that the packaged application has already
passed it. Installed browser/control and clean-host results are recorded
separately from source tests.

Leave a manual demo running until its owner confirms stop. Finite qualification
runs retain their watchdogs and terminate only their own processes.
