<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Optional CPython payload in the existing preview package

This is a Source-only port of the optional Python payload onto current Main’s
existing M70 package format. It adds no guide generation or camera behavior.
An absent
`python_binding` input takes the original four-role path and emits no Python
manifest field or namespace. The four executable roles, accepted viewer graphs,
examples, notices policy, archive rules and installed verification are retained.
Older guide generations do not admit this optional input. No wheel, maturin,
embedded interpreter, separate packaging framework or SDK is introduced.

Only Ubuntu24.04 x86-64, GIL-enabled system CPython3.12 is selected. The
`abi3-py312` name is an ABI floor, not cross-version, free-threaded, PyPy or other
platform qualification. The complete retained native Python file remains a
fixture, not an executable claim. The focused external original SDF-string
method and separate actual close/listener observations must still run later.

## Explicit inputs and validation

The optional input has exactly these fields: `schema_version`1, `target`
`ubuntu-24.04-x86_64-cpython3.12-gil-abi3-py312`, `source_commit`, four-key
`module` and `namespace` file cards, `cargo_messages` plus its SHA256,
`build_environment`, four-key `build_admission`, and `needed_libraries`.
A file card contains absolute canonical `path`, SHA256, bytes and numeric mode.
None of these actual inputs exists merely because this Source was authored.

The commit must equal the packaged simulator commit. The namespace must be the
exact current `python/gz/sim/__init__.py` Source input. File links, linked parent
paths, wrong sizes/modes/hashes and special permission bits are refused. Only a
separate optional build records `PYO3_BUILD_EXTENSION_MODULE=1`, with
`PYO3_PYTHON=/usr/bin/python3.12`. Normal hooks still require the extension
variable to be truly absent, including rejection of an explicitly empty value.
The distribution build must not replace or bypass normal linking/admission.

The build admission is the actual maintained
`PYTHON_BINDING_BUILD_INPUT_CUSTODY_CLEAR` report: identical pre/post interpreter,
header/link file, complete selected-package inventory, selected header membership
and ownership projections, eight actual zero metadata children (four per phase),
unchanged selected profile/helper/namespace/crate/native-fixture/consumer Source
hashes, and the admitted CPython3.12 shared-library file. The report is consumed
as retained input; the packager neither installs Python nor reruns metadata.
The producing bounded controller and independent retained DATA review must bind
that report to the actual build and current Source. Admission of headers alone
is not a functional extension or pristine import pass.
The fourth metadata role is `package-files`: only the seven pinned CPython
packages define header membership. Foreign Pillow/SIP neighbors are not packaged
or admitted. The required and resolved CPython files still pass exact ownership
and custody checks. A previous six-command report cannot stand in for this new
eight-command protocol; actual build and retained DATA inputs remain required.

The module is read through a bounded ordinary-file descriptor, with matching
hash and before/after file identity. The ELF reader admits x86-64 ET_DYN, bounded
program/section/dynamic/string/symbol tables, exactly one visible global function
`PyInit__gz_sim_rs`, and no PT_INTERP, RPATH or RUNPATH. It records actual undefined
Python symbols and requires those names to be exported by the admitted actual
CPython library. It never loads either file. A direct libpython or native SDK
link is rejected. The fixed system SONAME set is libc, libm, libgcc_s, pthread,
dl, rt, the x86-64 loader, libssl.so.3 and libcrypto.so.3. The OpenSSL3
requirements arise through the existing Scene/Fuel HTTP dependency; they are
distro runtime libraries, not a native Gazebo SDK dependency. Any other
requirement needs a separately reviewed scope change; it is not silently bundled or ignored.

Each direct/transitive system dependency must have an explicit ordinary `/usr`
file card, matching actual ELF SONAME and closed dependencies, and captured
distro package/version. The loader is mandatory. At most16 library records,
32MiB each and128MiB total are admitted. Package/version ownership is supplied
by the maintained actual metadata producer and independently reviewed; ELF bytes
do not prove dpkg ownership. No system library or libpython file is copied into
the Python payload. Actual pristine runtime package/loader closure remains a
separate required observation.

The successful release Cargo JSON stream must select exactly the actual
`_gz_sim_rs` cdylib+rlib target at the current crate Source path, release opt3,
non-test profile, no crate features and one terminal successful build event.
The PyO3 compiler witness must be exact0.30.1 with `macros` and `abi3-py312`,
without auto-initialize. Source-built output remains provisional until retained
DATA and later runtime gates pass; a synthetic ELF used by unit tests is not a
compiled product.

## Existing assembly, manifest and notices

Only when the optional input is present, one `python` Cargo metadata configuration
is added to the existing required four notice configurations. Every actual
Python compiler artifact package must be included, with source-backed license
texts under the unchanged notices policy. Missing package texts remain failures;
CPython/distro redistribution requirements must be separately recorded if any
runtime distribution input is shipped. The current module contains no bundled
Python runtime or SDK.

The existing checked copy/archive path places exactly two ordinary0644 files:

- `python/gz/sim/_gz_sim_rs.abi3.so`
- `python/gz/sim/__init__.py`

There is no parent `python/gz/__init__.py`; `gz` remains a PEP420 namespace.
Both files enter the existing complete hash/size/mode manifest and archive CRC,
inventory and relocation checks. `python_binding` adds target, commit, these
literal roles and hashes, required SONAMEs, undefined Python symbol observations
and captured system-library identities. Build-host paths are not installed in
this field. Installed verification requires Python manifest entries if and only
if the optional record exists, and requires M70 when it exists. It checks the
exact optional roles,0644 modes, file bounds and no extra Python namespace files,
then applies the unchanged full
inventory/hash/notices checks. It does not import the extension or claim that
static ELF admission proves runtime success.

## Required later cycle

Finish independent whole Source review and batch fixes before checks. Root must
bind genuine same-Source normal and independent local DATA before a
provisional build. Use one serially admitted fresh target with offline locked
release Cargo; preserve all current Source, Cargo, Python and toolchain custody.
The optional environment must not leak into normal checks. Exact hosted/official,
native interoperability, full coverage and all retained product gates still
apply before acceptance/publication. Build/init/import/close must be bounded by
actual external watchdogs and owned process/container cleanup; the library's
blocking shutdown has no invented finite-time guarantee.

A later pristine Ubuntu24 CPython3.12-only container must have no source tree,
SDK, compiler or network-driven module lookup. Run the unchanged focused original
method against the copied real namespace/module, prove its file origins/hashes,
then separately observe real explicit/context close and no owned listeners.
Retain actual child statuses, stdout/stderr, image/container identity, package
versions, ELF/link evidence and final custody. No such operation has run here.
All earlier failed evidence, Fuel, frozen candidates and the protected no-expiry
demo remain untouched.

## Installed lifecycle consumer Source

The separate external consumer
`crates/gz-sim-python/tests/consumer/test_server_lifecycle.py` exercises the real
installed binding. The existing `test_sdf_string.py` counterpart and complete
native fixture remain byte-exact. Neither consumer is added to the installed
Python payload. They consume the same exact two Python roles, bounded build-input
admission and public binding APIs.

After the same-Source normal/local-DATA and provisional package prerequisites,
copy the consumer as a test input into the pristine environment, without a
source checkout or source mount. The actual installed prefix must be read-only
for the namespace/module imports and the complete consumer run. The existing
external watchdog must bind its actual Source bytes and the actual package
manifest digest, then invoke system
CPython with isolation and bytecode writes disabled, for example:

```sh
/usr/bin/python3.12 -I -B /run/consumer/test_server_lifecycle.py /opt/gz-preview --manifest-sha256 ACTUAL_MANIFEST_SHA256
```

The digest must come from the retained same-Source package evidence. The consumer
hashes that manifest and admits the actual bounded installed `bin/gz-preview`
Source bytes. It compiles and executes those exact admitted bytes in the verifier
module namespace, retaining its file/spec metadata but never asking its loader
to read Source or a bytecode cache. `-B` prevents cache writes, not cache reads.
The existing complete prefix inventory/hash/notices verifier remains in use;
its only new branch validates the optional Python manifest roles. Only after
it rejects extra files, including caches, are the actual namespace and extension imported
from the pristine read-only prefix. Before constructing a Server the consumer
checks the exact module/namespace paths, hashes and modes, actual extension
loader and exports, and the sole installed PEP420 `gz` namespace location. It
does not accept an already imported `gz` or fall back to a source checkout.
Invoke this standalone program rather than importing it through unittest
discovery. The supervisor must require its actual zero child exit and final
`method_completed: true` report; an import or a zero-test unittest summary is
not this consumer observation and does not add a normal-suite pass.

Actual one-step runs precede explicit/idempotent close and normal/exceptional
context exits. Valid `run`, `has_entity` and `__enter__` calls on every closed
object must raise the real `server is closed` error; an exception raised inside
the context must propagate unchanged. Configuration and installed file hashes
are checked again after consumption. These controls do not substitute for the
unchanged original SDF-string method or the broader native Python suite.

The consumer joins its own socket-fd inodes to bounded `/proc/self/net/tcp` and
`tcp6` tables. One ephemeral loopback listener is an explicitly tagged consumer
method control: it must remain present across Server close, then disappear when
the consumer closes it. It is never a Gazebo listener or an interoperability
claim. The binding's explicit network configuration has no listen/connect
endpoints and disables multicast/gossip; empty listener observations therefore
do not prove that close destroyed a listener that never existed. Observations
are point-in-time owned TCP samples, not all-process socket/UDP or thread-exit
proofs. A changing owned socket set fails the observation rather than claiming
an empty result.

The bounded stdout report includes the real PID/start ticks, installed origins,
file hashes and close/refusal/listener observations. Only the external supervisor
owns the actual timeout, output limits, child exit/reap and any owned forced
cleanup. It must retain genuine process/container identity and exit evidence;
the consumer cannot prove its own later process death. No finite shutdown time,
global asynchronous-thread disappearance, runtime pass or package qualification
is claimed by this Source. No import, package build or consumer execution has
run for this increment.

## Current Main port and regression scope

This port starts from Main a6f6d207, not the frozen ee9-based Python candidate.
The earlier candidate’s normal, hosted, build and installed results remain bound
to its own Source and do not qualify this port. Current Main’s three-role
M44/M60/M65 formats, explicit four-role M70 format, 41 installed M70 example
worlds, guides, viewer, archive and absent-Python behavior remain unchanged.
M76 added Source camera metadata without refreshing that installed payload;
this change imports no M77 guides, six-example expansion or mixed-camera
launcher behavior. Python input remains refused for non-M70 generations.

The separate synthetic Python package regression leaf preserves all sixteen
Python control identities and their ELF, ABI, provenance, ownership, notice,
archive, relocation and refusal predicates. The existing absent-input control
also checks valid feature-free M44/M60/M65 inputs reach the explicit Python
generation refusal before output, then restores and admits the M70 payload.
Its fixture delegates to the
existing M70PreviewPackage setup instead of the unavailable M77 setup; its
foreign-generation mutation selects M65 instead of the now-supported M70.
Every existing Main package/runtime test body remains unchanged. Synthetic
ELF fixtures are not loadable-extension or installation evidence.

The native/Python build profile, Cargo graph, verification and matrix CI joins
are independently integrated by Root. Genuine current build inputs and actual
compiled dependency/DSO ownership observations remain required; the packager
does not infer them from predecessor graphs, names or SDK paths. No formatter,
compilation, tests, package assembly, ELF validator, import or runtime check has
been executed for this port during Source authoring.

These empty-world Python checks require no new browser session. Existing
viewer/package obligations are preserved and are not claimed complete by this
Source port.
