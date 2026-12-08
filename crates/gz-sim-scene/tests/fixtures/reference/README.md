<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Retained joint-effort reference

`joint_effort.json` is the unchanged native reference previously stored in
`gz-physics-dart/tests/fixtures`. Existing Rapier Scene and Server controls still
compare against its observations. D33 retires the DART and MuJoCo adapters and
campaigns; this data does not select or load either adapter.

The original generator was
`crates/gz-physics-rapier/tests/fixtures/joint_effort.cc` in frozen `f6877006`
source. The expanded D34 instruction removes owned C++ generators and dedicated
compiler/probe infrastructure from this candidate. The captured JSON, recorded
source hash, upstream attribution and existing Rust comparisons remain unchanged;
the fixture controls bind the historical identity without compiling or reading
a deleted generator. This removal does not recapture data or claim a new result.
