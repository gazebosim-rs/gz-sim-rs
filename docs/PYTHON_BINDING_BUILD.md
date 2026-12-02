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

Python and native profiles share Ubuntu24.04 amd64 but have independent exact
snapshots. Native27 selects20261202T090000Z after exact host Git drift; its lock
and signed package proof require a fresh SDK. The seven-package Python profile
stays byte-for-byte unchanged at20261201T150000Z. Native source commits, compiler
flags and vendor bytes remain unchanged. Its package set excludes Expat; the
Python records require libexpat1>=2.6.1-2ubuntu0.7. Other dependencies are resolved
normally through the signed Python snapshot; no broad package-version allowance
or host downgrade is introduced. Native tool/linkage validation remains mandatory.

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
unchanged. Both native and Python installations
precede CI's existing SDK build/validation; this does not request an extra SDK
build. No helper network, APT or cryptographic operation is hidden in profile or
release loading.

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
installed interpreter import, and the exact external native case remain later
mandatory package observations. The distributed extension must not accidentally
retain a direct `libpython` dependency; ordinary Rust test executables may link
it. Actual native DSOs and interpreter prerequisites must be recorded there.

This division follows the upstream0.30.1 manual-build and linking guidance:
https://pyo3.rs/v0.30.1/building-and-distribution . That version uses the
`PYO3_BUILD_EXTENSION_MODULE` environment variable rather than the historical
`extension-module` Cargo feature. No `auto-initialize` feature is enabled.

## Source status and verification

This prerequisite implementation and its pure/mocked negative controls passed
independent Source review in the independent Python slice. Root's one offline
workspace lock update completed; retained review confirmed only the Python
workspace record and six registry additions, with all old records unchanged.
One full offline locked metadata operation has independent retained review:
684 packages, 19 workspace members and 294 workspace targets. Its four pre- and
four post-operation Python metadata commands all exited zero, with stable input
custody. Default PyO3 ABI aliases do not admit extra runtimes or prove profile
graphs, compilation or ABI behavior. No build, tests, lint, formatter, CI or
product import has run for that slice. The completed custody record is historical;
normal/build operations still require their existing fresh admission. The unchanged
consolidated staged hook, strict source/profile coverage and exact hosted/retained
DATA gates remain required. Existing assertions, all retained native package
controls and failure histories remain. The no-expiry interactive
demo and Fuel work are outside this build prerequisite.

### Earlier combined-candidate header-selection correction

The prior frozen normal attempt reached three successful metadata children, then
rejected four Pillow headers and one SIP header found beside CPython's headers.
No Cargo, compiler, product test or coverage phase ran in that attempt. This
Source correction preserves that failure and all installed neighboring files.
Its package-owned selection and protocol changes require whole independent
Source review and the next consolidated verification; they are not a new host
admission, binding/runtime proof or qualification result.
