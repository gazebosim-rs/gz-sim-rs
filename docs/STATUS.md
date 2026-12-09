<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Gazebo Rust status

The current delivery is the bounded 1.0 release of the existing Linux x86-64
local CPU simulator. The [support matrix](SUPPORT.md) distinguishes its binary
distribution from the retained Rapier f64, TPE, multi-fidelity/XPBD, camera and
optional GPU source profiles. [Run a robot](LOCAL_CPU_MVP.md) or inspect the
[measured physics workloads](PHYSICS_RELEASE_ROADMAP.md).

The release starts at Main `8d29774eeaa89d8f923e184de52f758cb78c06bd`, following
accepted owned C++ source and dedicated infrastructure retirement. DART and
MuJoCo are retired; interoperability is [wire-only](WIRE_INTEROPERABILITY.md).
Golden data and historical outcomes remain preserved. Cancelled checks receive
no passing credit.

1.0 preparation is not release acceptance. The complete source batch and
independent review precede one consolidated required verification cycle, strict
coverage and staged checks, exact hosted CI, and source-bound package,
installation and publication evidence. Consult the [delivery plan](DELIVERY_PLAN.md)
and [public tracker](https://gazebosim-rs.github.io/rewrite-progress/) for actual
qualification and release state. A published older package keeps its original
contents until the new package is qualified and published.

Loaded ContactSensor wire support and the historical mixed-weld Rapier reference
case are not newly qualified by 1.0. Existing local contact observations and
multi-fidelity robot behavior remain retained. Unsupported retained work is not
cancelled by this bounded release.

The [pre-1.0 status history](https://github.com/gazebosim-rs/gz-sim-rs/blob/8d29774eeaa89d8f923e184de52f758cb78c06bd/docs/STATUS.md)
preserves the original implementation, coverage, reference and failed-run
checkpoints. Its former “current” and “Latest” headings describe their recorded
sources and dates. They are not current package inventories or instructions to
resume retired C++ work.
