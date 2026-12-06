<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent empty-world Python delivery on current Main

The current C++ source-removal successor starts from reviewed C5 staged tree
`4ea737526e69084efebcdb4b175f548c8353560e`, with HEAD at the exact
Main-integrated Python commit `f68770063cf5521ff1b65b1cdd12bb876a7c56d6`,
based on Main `d3bc936a`. C5 was Source-reviewed and formatted, but its full
normal was not invoked while the unchanged initial SSD reserve was unmet.
The original f687 local normal and independent retained DATA/consistency passed; hosted run
47552053166 attempt1 then failed both verify jobs during product verification.
Those failures and their complete available evidence remain real. Their causes
are under investigation; retiring C++ interoperability does not relabel that
run successful or qualify this successor.

On 2026-12-05 the owner cancelled C++ interoperability completely and selected
[wire-protocol interoperability](WIRE_INTEROPERABILITY.md). C++ API/ABI, client
SDK and native C++ process qualification requirements are cancelled, not completed.
The owner then expanded the removal to all owned C++ code and dedicated C++
infrastructure, including unsupported execution-entry tombstones. Frozen source
originals and historical outcomes remain preserved; no pass transfers to this
source-removal successor.
Existing Gazebo schemas/type names, keys, encoding, service/pubsub behavior,
cadence, wire-negative and lifecycle controls remain. The current retirement is
Source under preparation, with no successor verification or acceptance claim.

Earlier a6-based `12523bcf`/`21731ecf` and d3bc-based `f6877006` outcomes stay
bound to their exact sources. Main's local physics, GPU, XPBD, multifidelity and
humanoid work remains in place; this slice imports no M77 package generation,
example expansion or sensor wave. No Scene, Server or physics implementation is
replaced to support the empty world. Existing retained tests, supported profiles,
Python security admission and strict coverage gates remain authoritative.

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
custody and four pre/four post metadata commands. Current Cargo, verifier and
matrix-CI joins must retain that Python admission without a Gazebo C++ SDK or
native C++ client prerequisite. This does not cancel actual Rust dependency,
system-library ownership or package provenance requirements.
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
direct libpython link and copies no system DSO. The retained CLI, worker, viewer
and Python compiled dependency graphs must each satisfy the existing notice
requirements. No static table or Source review substitutes for an import.

## Retained originals and required proof

The complete original Python `server_TEST.py` fixture and the selected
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

### Historical a6-based native-refresh checkpoint

The following failure and preparation paragraphs are retained at their original
checkpoint. Their then-pending archive and SDK statements do not describe this
new integration. The later K SDK and native input publication remain evidence
for their own exact inputs, not a fresh N build.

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

### Required proof for the wire-only successor

Complete the retirement's production/tooling changes, regression Source,
documentation and independent whole Source review before one consolidated
mandatory normal. Preserve the final staged hook, supported headless and renderer
profiles, current target/Source roster, retained language-neutral wire controls
and every existing strict line and region coverage gate. Retire C++ API/ABI,
client-SDK and native C++ process checks explicitly; do not retain them as hidden
prerequisites or count their cancellation as a pass.

Python's five shipping files, including PyO3 wrappers, must separately exceed
95% lines and regions rather than borrow the test-inclusive crate report.
Fresh independent local retained DATA must preserve its applicable required RAW
comparisons and full closing custody. Both exact current hosted matrix jobs and
independent official retained DATA remain mandatory. Success originals require
actual whole CI success; failed runs retain failure evidence instead. Main
integration, promotion and acceptance retain their separate qualification guards.

Derive the Source/target/declaration roster from this reviewed successor; do not
transfer predecessor counts or failed hosted results. Applicable same-Source
release builds, ELF/dependency/notices/package/relocation, pristine installation
and both external Python consumers still require genuine proof. Preserve original
fixtures, retained regression bodies and numeric assertions. Remove owned C++
fixture sources and dedicated compiler/SDK/provisioning/capture infrastructure;
keep source originals in frozen candidates and Git history. Captured goldens,
compiler/SDK/environment/native-process records and old inventories stay historical;
they are not supported client/runtime requirements. The Python
CPython/PyO3 ABI, actual module provenance and installed lifecycle are retained.

No C++ SDK rebuild, native27 snapshot refresh or native peer replay is selected
for this retirement. Required runtime/system-library admission for the actual
retained Rust/Python product remains. The normal's initial reserves stay 129 GiB
SSD and 14 GiB shared memory, with existing runtime/memory floors and other bounds
unchanged. A fresh actual admission is required; Source preparation is not
resource proof, execution or acceptance. Set up the owner-queued bounded 1.0
milestone only after current delivery completion.

The empty-world Python slice requires no fresh GUI session. Existing
broader browser, phase, Main and release obligations remain separate.
Preserve the protected persistent demo until the owner confirms stop, and
obtain confirmation before a restart that ends it. Keep resource/fault
guards and finite operation/cleanup watchdogs. Preserve Fuel ownership,
frozen candidates and historical failures. This document changes no phase
clock, acceptance count or release designation.
