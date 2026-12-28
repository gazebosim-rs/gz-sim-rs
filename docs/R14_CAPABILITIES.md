<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# R14 camera package scope

The explicit R14 package binds five release executables to their exact source,
Cargo target/features and notice graph: camera-enabled simulator, rendering
worker, drive and joint helpers, and `gz-sim-control`. Existing CPU and M70
package generations keep their original inventories and behavior. This source
document is not a package or performance qualification result.

Images now take any supported size; see
[image sizes](CAMERA_CALIBRATION.md#image-sizes). This page records the original
64×64 work.

The new route admits one co-located, equally calibrated 64×64 RGB/depth pair.
The bundled scene uses 10Hz sensing and 1ms Rapier f64 simulation steps. Images
and the optional colored cloud derive from the same completed capture. No
second GPU pass, alternate worker protocol or transport implementation is added.

Depth is positive optical-forward axial metres, with positive infinity for
background. XYZ is in the loaded Gazebo sensor frame: +X forward, +Y left,
+Z up. Point fields are little-endian FLOAT32 x/y/z at offsets0/4/8 and UINT8
r/g/b at12/13/14, count1 each, point stride15 and row stride960. All4,096 slots
remain; background has three positive infinities and the output is nondense.
RGB bytes match the same captured image, including background. This is not a
ROS optical transform or PCL packed-RGB format.

Keep a consumer subscribed to both images or the selected cloud to activate
capture. CameraInfo-only demand keeps rendering lazy. One bounded worker slot
and the existing Busy/cancellation/demand-withdrawal rules apply. Pause/reset
and shutdown use existing ownership paths. Queue admission and a successful put
do not establish end-to-end delivery guarantees.

Required final evidence includes real capture, full numeric/byte checks,
pause/reset/reacquisition, worker retirement, exact installed relocation and
clean-host proof, normal staged verification, strict coverage and exact hosted
CI with independent audits. These remain pending until their actual results are
recorded. R13's owner exception does not waive R14 gates. No frame-rate,
arbitrary-hardware, sub30-minute successful verification or 2.0 release claim
follows from the implementation alone.
