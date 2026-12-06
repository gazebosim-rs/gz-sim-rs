<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Closed CPython binding build inputs

The optional binding is a Cargo-built `cdylib` and ordinary `rlib`, using upstream
PyO3 exactly0.30.1 with `macros` and `abi3-py312`. The supported product target is
Ubuntu24.04 amd64, system GIL-enabled CPython3.12. The stable ABI is a minimum
binary API boundary, not evidence for other Python versions, free-threaded Python,
PyPy, operating systems or architectures. See PYTHON_SDF_STRING.md for the
focused original case and the retained Python workflows that remain open.

## Separate prerequisite profile

`planning/python-bindings-lock.json` v2 selects exactly seven coherent CPython
interpreter/development packages at3.12.3-1ubuntu0.18 from its own signed Ubuntu
snapshot20261201T150000Z, `noble-security/main` only. The exact raw profile bytes
are SHA256-pinned by `scripts/python_binding_build.py` before JSON parsing. That
pin binds the curated release/index identities and all seven package identities,
archive hashes, complete dependency text and original stanza hashes; validity is
not inferred from digest syntax. Old .17, mixed versions, missing/duplicate or
other-suite records and foreign platform/snapshot inputs remain refusals.

Python admission is independent of the cancelled Gazebo C++ prerequisite. The
helper no longer reads `planning/zenoh-native-lock.json` or
`planning/zenoh-native-packages.json`, or compares a `NATIVE_PLATFORM`/native27
snapshot. Its own v2 profile/platform, exact raw `PROFILE_SHA256`, Dec1 security
snapshot and seven complete package records remain required. Removing that
cross-profile coupling neither admits another Python platform nor weakens the
interpreter, header, runtime/link-file, package-file or ownership checks.

The Python profile excludes Expat from its seven selected packages; the Python
records require libexpat1>=2.6.1-2ubuntu0.7. Retain the recorded hard-dependency
text and existing authenticated installation semantics. No broader Python
version allowance, host downgrade or replacement dependency solver is selected.
Actual retained Rust/Python tool and system-library provenance remains required.

CI uses the existing signed APT mechanism/options in a separate Python source,
lists and archives root, requesting only these seven explicit Python specs.
After APT authenticates the repository and before installing, `verify_apt_release`
checks exactly one `*_dists_noble-security_InRelease` against the curated raw
hash and size. Its scan is capped at256 directory members and its ordinary,
nonsymlink file read at1MiB, with stable path/descriptor and directory identities;
atime is excluded from comparisons. Its small returned file card is an identity
observation, not independent signature proof. CI retains those exact verified
InRelease bytes under the existing coverage artifact root using a bounded1MiB+1
read, hash/size equality and exclusive creation; the existing upload contract is
unchanged. The independent signed Python installation precedes both retained
verifier modes. C++ native27 archive/APT/vendor/SDK stages are retired; no new
C++ build or probe replaces them. No helper network, APT or cryptographic
operation is hidden in profile or release loading.

The retained first630-tree normal attempt stopped before compilation/tests:
all seven installed CPython packages were .18 while v1 required .17, and exact
admission correctly failed. Its partial packet remains historical. The coherent
v2 profile is a Source correction, not evidence that host headers, build inputs,
ABI, package output or CI have passed the required new admission and checks.
The release-identity regression uses deliberately synthetic bytes/pins and does
not authenticate them; genuine repository signature/index proof is retained
separately by the coordinator.

The Source-selected package records are not installed-host or CI evidence.
`scripts/python_binding_build.py` admits actual inputs before the verifier's
first workspace Cargo command. It uses the maintained `profile_process` runner
for four file-backed metadata commands, each with30seconds and1MiB per channel:
isolated CPython `sys`/`sysconfig`/platform metadata, exact installed dpkg versions
and status, `dpkg-query -L` for exactly the seven selected packages, and dpkg
ownership of the selected files. CPython runs with `-I -S -B`:
no user site, virtual environment influence, product import or bytecode writes.
The selected interpreter, sysconfig data/Makefile, normal and multiarch headers,
shared library and OS release have pinned descriptor/path identities and hashes.
Admission permits at most1024 files,2048 include-directory entries,32MiB per
file and96MiB total payload. Paths may use ordinary distro symlinks; both link
and resolved file identity are captured. Each resolved input must stay under
`/usr`, with the `/etc/os-release` distro alias handled explicitly. Symlinks do
not permit selecting an alternate SDK or Python prefix.

Header membership comes from that package inventory, rather than every neighboring
`.h` file. The complete inventory has a1MiB output cap and32768-row limit; only
exact empty `dpkg-query -L` separator lines are skipped after counting each row;
whitespace-only lines remain invalid and an all-empty inventory is refused. Only
headers beneath the three admitted include roots are selected. The existing2048
directory-entry bound still counts all encountered neighbors. The1024-file bound
applies to selected inputs. Pillow/SIP headers may coexist without being hashed
as CPython inputs or admitted as additional packages. Every selected header must
exist, including `Python.h`; required interpreter/config/link files must occur
in the inventory. Requested and resolved inputs must still be owned by the exact
seven packages. `/etc/os-release` retains its separate distro-file hash/custody
check; it is neither a CPython package member nor subject to their ownership list.

Between coverage profiles the verifier checks the same file membership, bytes,
inode/mode/size/timestamps, profile and namespace inputs. A final metadata capture
requires identical interpreter/link configuration, complete package inventory,
selected header membership, package versions/ownership and file custody. There
are four pre-check and four post-check metadata children; no additional package
query runs between profiles. Raw metadata streams and partial command exit observations survive
failure. The existing staged-evidence machinery retains the admission report,
profile-index binding and transcripts. `PYTHON_BINDING_BUILD_INPUT_CUSTODY_CLEAR`
means only that these actual build prerequisites remained stable. It is neither
a functional binding test nor an installed package/import acceptance result.

## Two linking modes

Normal checks fix `PYO3_PYTHON=/usr/bin/python3.12`. They reject inherited PyO3
configuration/cross/no-Python controls, Python path/home overrides, virtualenv or
Conda selection and `LD_PRELOAD`. `PYO3_BUILD_EXTENSION_MODULE` must be absent,
including an explicitly empty value. PyO3 therefore supplies ordinary interpreter
linking for Rust test executables. The Python development inputs must actually
be admitted on both the local host and CI; their presence on one host proves
nothing about the other. No test bypass or alternate coverage policy is added.
Benign `PYTHONUNBUFFERED` and `PYTHONDONTWRITEBYTECODE` flags are explicitly
preserved; they do not select an interpreter, prefix or linking configuration.
Cancellation retains partial evidence and launches no post-admission child.

Only a later optional distribution `cdylib` build sets
`PYO3_BUILD_EXTENSION_MODULE=1`. It must not leak into workspace tests or hooks.
The existing packager may copy Cargo's shared object into the `gz.sim` namespace;
there is no embedded Python runtime, maturin, wheel framework or dependency of
the simulator executable on Python. Linux extension ELF/link closure, pristine
installed interpreter import, and the unchanged original external Python case
and installed lifecycle consumer remain mandatory package observations. The distributed extension must not accidentally
retain a direct `libpython` dependency; ordinary Rust test executables may link
it. Actual system DSOs and interpreter prerequisites must be recorded there.

This division follows the upstream0.30.1 manual-build and linking guidance:
https://pyo3.rs/v0.30.1/building-and-distribution . That version uses the
`PYO3_BUILD_EXTENSION_MODULE` environment variable rather than the historical
`extension-module` Cargo feature. No `auto-initialize` feature is enabled.

## Current wire-only Source boundary

The active [wire-only retirement](WIRE_INTEROPERABILITY.md) starts from the
locally checked `f6877006` candidate. Its local normal and retained DATA passed;
its exact hosted attempt failed both verify jobs. No outcome is transferred to
this successor and no failed C++ run is relabelled. The complete retirement,
regression Source, documentation and independent review precede consolidated
verification. Python CPython/PyO3 ABI, exact seven-package admission, header/file
ownership and all eight pre/post metadata commands remain. Admission/report
schemas and custody states are unchanged; no historical native SDK is assigned
to the wire-only candidate.

The owner-expanded removal also deletes owned C++ source, dedicated SDK/build/
provisioning/capture paths and unsupported execution-entry tombstones. Preserve
frozen source originals, recorded identities and captured data; no C++ recapture
is required. This does not remove protoc/schema inputs, retained C FFI or actual
system-library admission used by Rust/Python. The active coverage contract selects
`interoperability = "wire-protocol"` and
removes C++ reference/native-peer/runtime-probe roles. Retained CPU/GPU,
production/shipping line and region coverage, staged custody, both exact hosted
jobs, official retained DATA and applicable installation consumers still need
actual same-Source proof. The wire-only successor is unqualified. Set up the
bounded 1.0 milestone only after current delivery completion.

## Historical source status and verification checkpoints

All paragraphs below preserve earlier candidate checkpoints, including their
then-active native27 profile/SDK joins and original failures. Those C++-specific
prerequisites and old helper snapshot-refusal regression obligations are now
cancelled; the following wording is historical, not an active command or proof
requirement. Existing native input manifests, binary provenance and outcomes stay
unchanged. The current independent Python admission above supersedes only that
cross-profile coupling; no retained Python predicate or numeric oracle is relaxed.


This is an unqualified Source port onto current Main
`a6f6d20766748e0b9b46e2fc395841a2941b1a83`. The build helper, exact Python
profile, embedded regressions and original external consumers come from the
reviewed `12523bcf` branch. The binding's twenty Rust controls preserve actual
configuration, backend-error, ownership and lifecycle oracles; the Python helper
controls retain their exact profile, header-membership and custody refusals.
No production Scene, Server or physics implementation is imported from that
branch. Two unchanged original SDF inputs remain data-only negative fixtures for
the raw empty-world gate.

Current Main's workspace members, patched dependencies, native gate and both CI
matrix roles must be preserved. The coordinator owns the minimal workspace/lock
addition and native/verifier/CI integration. The prior branch's684 packages,
19 members and294 targets are historical counts, not this Main candidate's graph.
The current-Main normal attempt ran all 557 Python checks successfully, then
stopped at native SDK admission after 628.230 seconds: the host had uuid-dev and
libuuid1 at 2.39.3-9ubuntu6.7, and libsqlite3-dev and libsqlite3-0 at
3.45.1-1ubuntu2.12, rather than the selected 6.6 and 2.8 versions. This is a
native prerequisite failure, not a Python failure or a qualified normal result.
That failed candidate and its evidence remain frozen.

The successor selects native snapshot 20261203T090000Z with only those four
version changes. The authenticated nine-input capture initially failed its
old 40-record membership predicate. A separate retained-only inventory then
found all 27 desired packages, all old 40 memberships and exactly two additional
SQLite records in noble-updates/main, for 42 records. The other 23 native package
records and all seven Python packages are unchanged. Those curated inputs and
this correction completed independent Source review. The fresh SDK build then
returned actual child/Root0 in 196.509 seconds; independent retained DATA checked
its current native8 inputs, 1,238 installed files, 108 vendor files, tools, caches,
Ruby omissions, custody and successful functional probe. The Dec3 archive was
published as asset 829944129 and independently checked against its exact readback.
Input publication and these SDK observations are not feature or normal qualification.

The helper's same-ID regression now also refuses a coherent old Dec2 native
snapshot while preserving the exact Dec1 Python profile. Its remaining profile,
header and custody predicates are unchanged. Normal and extension builds need
actual successor admission and Source-bound evidence; no historical inode or
input-custody record is relabelled as current. The PyO3 default ABI aliases still
admit no additional runtimes.

The earlier review branch passed its own full normal, local retained coverage,
exact hosted CI and provisional package/clean-install consumers. These are
retained branch-specific results, not current-Main qualification or formal
acceptance. The unchanged mandatory staged hook, strict production/profile
coverage, full current matrix CI and independent local/official DATA remain
required, together with fresh installed-module proof. Preserve all failure
histories and Main's existing tests and gates. The persistent interactive demo
and Fuel owner's work are outside this build prerequisite.

### Cargo library target grouping correction

The next normal attempt passed all 559 Python checks, formatting and Clippy,
then stopped before headless test execution after 1,064.808 seconds. The grouping
code unpacked Cargo's library target kind as a singleton, but the actual Python
artifact reports `["cdylib", "rlib"]`. This failed attempt and its packet remain
frozen. No headless-test, coverage or whole-normal pass follows from it.

Cargo's [JSON target description](https://doc.rust-lang.org/cargo/reference/external-tools.html)
retains a list of crate types. The bounded grouping classifier accepts a nonempty,
duplicate-free list drawn entirely from `lib`, `rlib`, `cdylib`, `dylib` and
`staticlib`, selecting Cargo's [ordinary `--lib` test target](https://doc.rust-lang.org/cargo/commands/cargo-test.html).
A singleton `proc-macro` also selects `--lib`; mixing it with other kinds remains
refused. Existing singleton binary, test, example and bench selectors stay exact.
Empty, non-list, duplicate, unknown and mixed library/non-library kinds fail
before launching a test group. No `--cdylib` or `--rlib` command is invented.

The original kind array and its order remain in every prepared/executed record.
Only selector classification is shared; owner collisions, example companions,
exact executable roots, all build records and the complete executed artifact union
retain their original guards. A changed array order is still execution drift,
even when it would classify to the same selector. The original real-Cargo
eight-root/failure fixture is unchanged. Additional Source controls cover both
Python crate-type orders, strict malformed-kind refusal, absent/foreign/duplicate
roots, altered build records, missing full-union records and failure propagation.
Their outcomes remain unknown until the consolidated required verification.

The fresh SDK's eight inputs are unchanged by this verifier/test/documentation
correction, so the original fresh SDK remains subject to its existing validation;
no rebuild or historical qualification transfer is introduced.

### Historical combined-candidate header-selection correction

The prior frozen normal attempt reached three successful metadata children, then
rejected four Pillow headers and one SIP header found beside CPython's headers.
No Cargo, compiler, product test or coverage phase ran in that attempt. This
Source correction preserves that failure and all installed neighboring files.
Its package-owned selection correction was retained in the earlier branch and
is carried unchanged here. That history is neither a new host admission nor
current binding/runtime qualification.
