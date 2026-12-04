<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent empty-world Python delivery on current Main

This isolated candidate starts at actual Main
`a6f6d20766748e0b9b46e2fc395841a2941b1a83`. It ports the focused `gz.sim`
`ServerConfig` and real `Server` workflow from the earlier `12523bcf` review
branch. That branch diverged from Main. Its successful normal, independent
local DATA, hosted CI, provisional build, package and installed-consumer
observations remain historical evidence for its exact Source. They do not
qualify this integration or confer phase acceptance.

Main's local physics, GPU, XPBD, multifidelity and humanoid work remains in
place. This delivery does not import the ee9 sensor wave or M77 package
generation, guides or example expansion. No Scene, Server or physics
production implementation is replaced to support the empty world. Existing
Main tests, dependency patches, profile rules, matrix CI and signed APT
security checks remain authoritative.

## Bounded API and ownership

The supported input is an SDF UTF-8 string of at most 16,384 bytes containing
exactly one empty named world. The raw gate refuses explicit configuration,
models, includes, resources, plugins, lights, frames, joints and namespaces
before resource access. The maintained SDF parser still validates the version
and name. `sdf_string()` preserves the exact text and `sdf_file()` is empty.

`Server(config)` snapshots that admitted text and constructs the actual
Rapier-backed Scene and Server. Only `run(True, 1, False)` is admitted: the
real prepare-run, prepare-IO and tick calls must commit one advancing
iteration. `has_entity(name, 0)` checks the live world's kind, name and public
identity lookup. No fake world, cached entity answer or Python step counter
replaces those APIs. Unsupported modes and invalid values fail explicitly.

Objects retain creator-thread ownership and a nonblocking Rust mutex.
Construction, stepping and close release the GIL while using Rust-only
arguments. No Python callback or background simulation runner is introduced.
Each Server uses an explicit isolated Zenoh configuration with no listen or
connect endpoints and with multicast/gossip disabled. Explicit and context
close retire real Server ownership; close is idempotent. An exception from
a context body propagates. Underlying blocking shutdown has no invented
finite-time or global thread-exit guarantee. See [the API contract](PYTHON_SDF_STRING.md).

## Build and package boundary

Only Ubuntu 24.04 x86-64, system GIL-enabled CPython 3.12 is selected.
PyO3 is exactly 0.30.1 with `macros` and `abi3-py312`, without
`auto-initialize`. The ABI floor does not qualify another interpreter or
Python version. Normal embedded checks require an admitted system Python
and no `PYO3_BUILD_EXTENSION_MODULE` override. Only the separate optional
release cdylib build uses that extension-linking environment.

[Build admission](PYTHON_BINDING_BUILD.md) retains the exact seven-package
Python security profile, interpreter/header/link-file membership, ownership,
custody and four pre/four post metadata commands. Root owns its coherent
native-profile prerequisite and current Cargo, verifier and matrix-CI joins.
Current graph and Source declaration counts must be derived from this
candidate's actual inputs; no earlier package/member/target census transfers.

[Optional packaging](PYTHON_OPTIONAL_PACKAGE.md) uses the existing M70
four-executable format. An explicit Python input adds exactly
`python/gz/sim/_gz_sim_rs.abi3.so` and `python/gz/sim/__init__.py` as ordinary
0644 files under the existing manifest/archive rules. There is no parent
`gz/__init__.py`, bundled interpreter, wheel tool or new packaging framework.
Absent Python leaves the existing formats and payload behavior intact;
Python input for M44/M60/M65 remains refused.

Actual release Cargo events must identify the current module, Source and
PyO3 features. Static ELF admission checks initializer/symbols and the closed
system-library/ownership set, including libssl.so.3 and libcrypto.so.3 from
the existing Scene/Fuel dependency closure. It permits no SDK, RPATH or
direct libpython link and copies no system DSO. Native, worker, viewer and
Python compiled dependency graphs must each satisfy the existing notice
requirements. No static table or Source review substitutes for an import.

## Retained originals and required proof

The complete native `server_TEST.py` fixture and the selected
`ServerConfigTest.test_set_sdf_string` method remain unchanged. The external
consumer uses the real exported classes. The separate lifecycle consumer
requires a pristine read-only installed prefix, actual module origins and
manifest hashes, real close/context/refusal observations and an externally
owned deadline, output bound, child exit and reap. Sampled owned TCP
listeners are not a claim about all threads or finite library shutdown.

Two unchanged original SDF files are only negative inputs to the raw
empty-world gate: `environmental_data.sdf.in` and
`revolute_joint_original.sdf`, from gz-sim `71c60db3`. They are refused
before loading their systems or opening resources. Their presence does not
claim full environmental or articulated-world behavior. The original
fixture bytes and attribution remain intact.

The current-Main attempt passed all 557 Python checks, then failed native SDK
admission after 628.230 seconds because four installed native package versions
had advanced. This is not a Python defect or a successful normal qualification;
the failed candidate and complete evidence remain preserved.

The successor changes only the native prerequisite to snapshot 20261203T090000Z:
uuid-dev/libuuid1 select 2.39.3-9ubuntu6.7 and libsqlite3-dev/libsqlite3-0 select
3.45.1-1ubuntu2.12. The independent Dec1 Python profile, its hash and all seven
3.12.3-1ubuntu0.18 packages remain unchanged. The authenticated capture's old
40-record admission failed; a distinct retained inventory established 42 records,
with exactly two added SQLite noble-updates/main memberships, no missing desired
versions or equality endpoints, and the other 23 native package records unchanged.
The curated inputs are Source under review; the local archive is not uploaded,
and fresh SDK construction and acceptance remain pending.

Complete the successor Source review and batch all findings before one
consolidated required verification. The unchanged staged hook, both
profiles and current matrix CI, native interoperability, strict line and
region coverage, independent local and official retained DATA remain
mandatory. Python's five shipping files, including PyO3 wrappers, must also
exceed 95% lines and regions separately from the test-inclusive crate report.
Current release build, package/ELF/notices/relocation, pristine installation
and both external consumers require genuine same-Source observations. No
successor formatter, build, test, import or qualification result is claimed
by these documents; the failed predecessor observation above is historical.

The empty-world Python slice requires no fresh GUI session. Existing
broader browser, phase, Main and release obligations remain separate.
Preserve the protected persistent demo until the owner confirms stop, and
obtain confirmation before a restart that ends it. Keep resource/fault
guards and finite operation/cleanup watchdogs. Preserve Fuel ownership,
frozen candidates and historical failures. This document changes no phase
clock, acceptance count or release designation.
