<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Historical C++ Zenoh client reference — cancelled scope

On 2026-12-05 the owner directed: “Let's drop c++ interoperability completely.
We will only support interoperability at the wire protocol”. The C++ API/ABI,
client SDK/header, native27 provisioning and native C++ process qualification
requirements described below are cancelled, not completed. No bootstrap,
metadata fetch, installation, compiler, probe, native peer or SDK validation
command in this historical guide is an active requirement or execution request.
The expanded owner instruction also removes owned C++ source and all dedicated
C++ infrastructure, including active native SDK/provisioning configuration locks
and unsupported bootstrap/probe entry-point tombstones.
The old recipes below describe frozen historical originals; their referenced
executables and source need not exist in this candidate and must not be recreated
to replay them.

The active contract is [WIRE_INTEROPERABILITY.md](WIRE_INTEROPERABILITY.md):
preserve existing schemas/type names, keys, encoding, service/pubsub/cadence,
lifecycle and negative wire controls over unmodified upstream Rust Zenoh. This
decision introduces no custom transport or replacement C++ framework. The
optional Python binding keeps its independent signed seven-package admission
and CPython/PyO3 ABI under [PYTHON_BINDING_BUILD.md](PYTHON_BINDING_BUILD.md),
without requiring these native27 manifests or a C++ SDK. Actual system-library
and package provenance for retained Rust/Python products remains applicable.

The complete original guide body below is retained as historical fixture and
provenance context. Its use of “current”, “required”, “must” or executable
examples refers only to its original checkpoint. Old manifests, archives,
SDKs, failures and public input assets remain immutable outside this source-only
removal batch. No cache deletion is released here. Cancellation does not
relabel a failed run, transfer an old pass or create current qualification.
The wire-only successor is Source under review and remains unqualified.

## Retained original guide body

## Current Main host prerequisite refresh

This Source port targets Main `a6f6d20766748e0b9b46e2fc395841a2941b1a83`
for the optional empty-world Python integration. It selects the Ruby-free
27-package native prerequisite and fixed `20261203T090000Z` signed metadata,
retaining exact Git `1:2.43.0-1ubuntu7.5`. The Python security profile remains independent
at `20261201T150000Z`/.18. Main's existing signed/archive APT installation,
damaged-transitive-package refusal, native functional clients, coverage and both
CI matrix roles remain requirements; this helper does not replace them.

The first current-Main normal on frozen tree `b1cb6e9e` failed exact native host
admission. A read of all 27 native and seven Python package versions found four
native changes: `uuid-dev` and `libuuid1` require `2.39.3-9ubuntu6.7`, while
`libsqlite3-dev` and `libsqlite3-0` require `3.45.1-1ubuntu2.12`. The other 23
native versions and all seven Python versions remain exact. The cause of the
installed package changes is unknown; no installation or downgrade is part of
this Source correction.

The one Dec3 metadata capture fetched all nine inputs and completed all three
signature commands successfully, then returned failure at the old 40-record
membership assertion. A separate retained-only inventory completed and found
all 27 desired versions in 42 signed records. The old 40 memberships remain,
with only the two SQLite packages additionally present in `noble-updates/main`.
No desired version or equality endpoint is missing, and the other 23 complete
package records are unchanged. Both original outcomes and their inputs remain
retained; inventory completion does not turn the failed capture into a pass.

The selected proof must retain all 42 records and their complete hard-dependency
fields, without dropping those two SQLite rows or broadening versions. The five
native source commits, vendor bytes and compiler/transport flags stay unchanged.
The changed lock, proof and bootstrap define a new native input domain, so the
older Dec2 SDK cannot qualify it. A fresh client build, functional probe, exact
host admission and the mandatory current-Main normal, coverage, hosted and
independent retained audits remain pending. The earlier Python review branch's
evidence remains historical at its original Source. Do not rewrite an old
environment manifest or treat this new Source as qualified.

The dated incident sections below describe that preserved branch history.
They do not qualify this Main integration or retire any Main test or gate.


This new client-only profile provisions the C++ dependencies used by simulator
interoperability fixtures. It does not change the historical Zenoh-OFF profiles,
qualify an entire C++ SDK test suite, or introduce a Rust ZeroMQ target. The
ordinary functional fixtures, strict coverage, staged checks and hosted checks
remain required. No new full SDK build or hosted acceptance is claimed yet.

`planning/zenoh-native-lock.json` pins the existing five canonical source commits (gz-cmake, gz-utils, gz-math,
gz-msgs and gz-transport),
Ubuntu 24.04 amd64 exact install package versions and the ROS Jazzy
`zenoh_cpp_vendor` Debian archive. The archive version is
`0.2.11-1noble.20260914.172423`, SHA256
`94325816203f7017b57713975d00ff63a5e5e304d31a5bfb1e992ddb06664c37`.
It supplies Zenoh C/C++ 1.8.0. This is the selected native vendor's existing
kernel, including its unstable-API and shared-memory build features; the
functional probe disables shared memory. Those C++ package features do not
enable unstable features or unsafe application code in Rust.

CI retrieves the same locked archive from the project's `native-build-inputs-v1`
non-Latest build-input prerelease. This preserves the exact bytes after the ROS
mirror returned 404 and the canonical HTTPS endpoint failed hostname validation.
The canonical publisher URL remains in the unchanged lock and provenance. The
existing SHA-256 and Debian control-field checks are unchanged, and every hosted
run still builds and validates its own fresh SDK. An archived input is not a
cached SDK, feature acceptance or permission to bypass signatures or TLS.

The script extracts that verified archive privately and uses its relocatable
CMake targets. It does not install packages, modify vendor code, require ROS to
be installed, or use machine-specific expected ELF hashes. It requires the
locked host packages before building. Provision them from the fixed Ubuntu
snapshot rather than a live unpinned package repository.

The 15 original direct build pins and their 12 strict equality dependencies
must all be authenticated in the selected
`20261203T090000Z` noble, noble-updates and noble-security main/universe indexes.
`planning/zenoh-native-packages.json` records their package archive hashes and
filenames, the signed release hashes and the six compressed index hashes/sizes.
The Ubuntu archive signing key is
`F6ECB3762474EDA9D21B7022871920D1991BC93C`. Repeat the metadata-only check with:

```sh
python3 scripts/bootstrap-zenoh-native.py --verify-packages-only
```

That command verifies HTTPS downloads, `gpgv` signatures, index hashes/sizes and
the exact package records. It downloads only metadata, installs nothing and
does not build the SDK. Raw signed inputs and verification streams remain in
`artifacts/zenoh-native-package-metadata`. Historical release expiry does not
replace signature or content-hash verification.

## Historical exact dependency closure (2026-11-29)

M117's frozen `04b31ed5` passed its full normal and independent local DATA.
Its first hosted attempt failed during APT installation, before product checks:
`libsqlite3-dev=3.45.1-1ubuntu2.8` requires exactly the same runtime version,
while APT selected the newer `libsqlite3-0=3.45.1-1ubuntu2.11`, which is present
in the updates index. The installer's selection reason is unknown.
All signed indexes had downloaded successfully. This was an incomplete explicit
install closure, not a snapshot availability failure. Preserve that failed run
and its original logs; a local pass does not turn it into hosted qualification.

The isolated integrated successor preserves every original direct version and
adds all twelve recursively required strict `Depends`/`Pre-Depends` equality
packages to the lock: CMake data; three protobuf runtimes; TinyXML2, ZeroMQ,
UUID, SQLite and spdlog runtimes; and three binutils components. The resulting
27 exact install and host-verification pins have 40 signed suite records.
SQLite runtime 2.8 is present in the retained noble-security index. The same
nine-member signed metadata archive, its public URL and SHA-256 stay unchanged.

Each selected package record now binds the complete hard-dependency field text.
The bootstrap preserves folded fields, rejects missing, ambiguous or conflicting
strict equalities, and requires every equality endpoint at its locked version.
The signed-index comparison includes both dependency fields. General version
inequalities, virtual providers, alternatives without a strict equality and
recommendations remain APT's responsibility; this is not a replacement package
solver or a claim that installation has passed. Existing signature, index,
archive, Ruby rejection, host-version and functional checks remain mandatory.

Changing the lock, package proof and bootstrap changes three of the eight
native reference inputs. The previous SDK remains historical evidence; it
cannot qualify the new input domain. No host package installation or downgrade
is authorized by this source change. Complete the whole implementation,
regression source, documentation and independent review before one consolidated
qualification cycle for the combined native correction and reviewed M118–M121
rate controls. The real `04b31ed5` parent supplies normal/local evidence only;
its failed hosted result is not inherited as a pass. The full normal, every
strict coverage base, exact hosted CI, independent audits and formal acceptance
gates remain required for the new candidate.

## Historical host dependency refresh (2026-11-29)

The host security update installed binutils `2.42-4ubuntu2.11`; the prior
reference pinned `2.42-4ubuntu2.10`. The fixed snapshot and signed metadata now
select the installed version, retaining the other fourteen exact direct pins,
all five source commits, compiler flags and Zenoh vendor bytes. The bootstrap
and metadata stager still reject any other snapshot, including the retired one.
The original signed inputs, source trees and reference remain historical evidence.

Changed readelf and Kerberos library bytes require a fresh C++ reference build
and functional probe. Do not rewrite an old environment manifest or transfer its
qualification. The new reference and M117 successor still need the normal hook,
strict coverage, independent local audit, exact hosted CI and official audit.
No host package installation or downgrade is part of this correction.

## Ruby-free client selection

The Rust products and their active tooling do not use Ruby. The selected C++
reference no longer requires the Ruby host package or builds gz-tools, whose
`gz` dispatcher is a Ruby program. The upstream source pins, C++ client fixtures,
compiler flags, Zenoh kernel and functional checks remain unchanged.

The pinned gz-msgs and gz-transport sources unconditionally install four Ruby
command shims and four dispatcher-only YAML registrations, even when gz-tools
is absent. They provide no CMake switch to disable those files. After a fresh
build, the bootstrap explicitly omits only those eight known outputs from the
selected installation, before the C++ probe runs. It compares each output with
its retained generated build file and owning CMake install manifest before any
removal. The environment records the exact omitted paths and hashes; subsequent
validation checks those retained originals and rejects restored or unexpected
Ruby outputs. C++ libraries, headers, protobuf outputs, topic/service binaries
and all functional checks remain selected. The upstream sources stay unmodified.

This changes the bootstrap input identity. An older six-repository environment
cannot qualify this selection; build and validate a fresh reference and run the
normal simulator checks against it. Do not rewrite an old environment manifest
or transfer its qualification. Historical locks and upstream inventories remain
retained evidence, not active Ruby requirements. A pre-existing system Ruby is
not removed, required or invoked by this bootstrap.

Implementation and regression source must complete independent review before
one consolidated verification cycle. A source-only change is not proof that the
fresh Ruby-free C++ reference or hosted CI has passed.

After the locked dependencies are provisioned:

```sh
python3 scripts/bootstrap-zenoh-native.py --jobs 2
python3 scripts/bootstrap-zenoh-native.py --validate-only
```

`--local-sources` may supply canonical Git repositories, and `--vendor-archive`
may supply the same checksum-verified archive offline. Builds require a fresh
output root. Existing completed references are checked with `--validate-only`.
Sources remain clean and builds live outside the source directories. Release
client libraries use `BUILD_TESTING=OFF`; this bootstrap does not count missing
native unit suites as passing. Simulator interoperability fixtures are separate.

The transport must configure both `GZ_TRANSPORT_ENABLE_ZENOH=ON` and
`HAVE_ZENOH=ON`. The native default implementation remains `zeromq` solely to
record the selected existing C++ build configuration. Every functional child
explicitly selects `GZ_TRANSPORT_IMPLEMENTATION=zenoh`, with isolated TCP
configuration and multicast/gossip disabled. A missing Zenoh build is an error,
never an OFF fallback. The small probe checks actual matching, publication,
receipt and negative-zero preservation on that selected implementation.

`environment.json` is published only after source, package, tool, cache,
installed-inventory and dynamic-link checks succeed. It records actual compiler,
header, library and probe hashes for this build. Validation rejects drift,
foreign Gazebo/Zenoh libraries, escaping links and stale files. Different hosts
may produce different SDK ELF hashes; each must qualify its own source-bound
build and run the unchanged functional fixtures. The manifest does not qualify
an unrelated pre-existing prefix such as the author's local installation.


## Historical exact Git host dependency refresh (2026-12-02)

The independent Python full normal at `366483ca` failed exact host admission:
Git was `1:2.43.0-1ubuntu7.5` while the reference required
`1:2.43.0-1ubuntu7.4`. Its functional tests passed; its failed terminal outcome
and partial coverage packet remain unchanged. The package change's cause is
unknown. A complete read of all 27 installed versions found only Git differs;
recorded compiler and library files still match historical evidence.

This correction selects the fixed `20261202T090000Z` native snapshot and exact
Git `1:2.43.0-1ubuntu7.5`. All other 26 version pins, strict equality dependency
closure, five source commits, compiler flags and vendor archive bytes remain.
All nine metadata members must be authenticated by the same signing key and
hash/size checks before the new package proof is admitted. No live repository,
version range, signature bypass or host package installation/downgrade is used.

The changed lock, proof and bootstrap require a fresh client build and functional
probe. Do not rewrite the old SDK manifest or reuse its qualification for the
new native inputs. The Python package profile stays independently pinned to
`20261201T150000Z`. Old snapshot inputs and failures remain historical evidence;
the normal hook, strict coverage, exact hosted CI and audits remain mandatory.
