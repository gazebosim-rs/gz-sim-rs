<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent empty-world Python delivery on current Main

This isolated candidate integrates the bounded Python delta onto actual Main
`d3bc936a023cdfff73ae60b7ec333f73d609ca09`, preserving its two commits since
`a6f6d20766748e0b9b46e2fc395841a2941b1a83`:
`dbcd5dcfd4e3ed4c99547a15d344807f8e2875b9` and `d3bc936a`.
The Git-only preparation staged the exact a6-based `21731ecf` candidate delta
on that Main: 42 intended paths, with all other 4,287 Main paths and their
physical modes preserved. Its initial staged tree is
`b2fac166f1b8b021f531f19c86146a6be4dac1ee`, with 4,329 Source files.
These are Source construction facts, not functional or qualification results;
the documentation changes in this batch still require integration review.

The selected `gz.sim` `ServerConfig` and real `Server` workflow came through
the earlier `12523bcf` and a6-based `21731ecf` candidates. Their normal,
independent local DATA, review-hosted, provisional build, package and installed
consumer observations remain historical evidence for their exact Sources.
The a6-based normal and completed local package/install chain are preserved;
no earlier outcome is transferred to this new d3bc-based integration. Review-CI
observations are not a new whole-CI or official result. No Main promotion or
phase acceptance follows from path separation or this Source preparation.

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

### Required proof for this d3bc-based integration

Complete the whole integration Source review and batch all findings before one
fresh consolidated mandatory normal. Preserve the final staged hook, both
headless and renderer profiles, current target/Source roster, native
interoperability and every existing strict line and region coverage gate.
Python's five shipping files, including PyO3 wrappers, must separately exceed
95% lines and regions rather than borrow the test-inclusive crate report.
Fresh independent local retained DATA must preserve the four required RAW
comparisons and full closing custody. Both exact current hosted matrix jobs
and independent official retained DATA remain mandatory; successful review-CI
originals may be retained as exact review-candidate proof, while Main
integration, promotion and acceptance keep their separate qualification guards.

Derive the new Source/target/declaration roster from this integrated candidate;
do not transfer a predecessor's selected target counts. The initial 4,329-file
accounting is not a test census. Current same-Source release builds,
ELF/dependency/notices/package/relocation, pristine installation and both external
Python consumers still require genuine applicable proof. Preserve the complete
original fixtures, regression bodies, numeric assertions and all previous
failures. No formatter, build, test, import or qualification run has occurred
for this new integration.

The existing K native reference may be reused only when all eight native inputs
are unchanged and the mandatory validators pass. A changed input requires its
own reviewed admission and build disposition; this Source integration does not
select an SDK rebuild, dependency refresh, archive upload or parameter change.
The normal's initial reserves remain 129 GiB SSD and 14 GiB shared memory, with
the existing runtime/memory floors and other bounds unchanged. A fresh actual
admission is required; Source preparation is not resource or execution proof.

The empty-world Python slice requires no fresh GUI session. Existing
broader browser, phase, Main and release obligations remain separate.
Preserve the protected persistent demo until the owner confirms stop, and
obtain confirmation before a restart that ends it. Keep resource/fault
guards and finite operation/cleanup watchdogs. Preserve Fuel ownership,
frozen candidates and historical failures. This document changes no phase
clock, acceptance count or release designation.
