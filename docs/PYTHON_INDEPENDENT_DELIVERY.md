<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent empty-world Python delivery

This candidate starts at accepted `ee9d92c8`. It adds the focused `gz.sim`
`ServerConfig` and real `Server` workflow for one empty named SDF world, its
closed CPython 3.12 build inputs, optional package contents and installed
consumer. It does not incorporate the queued simulation and sensor candidate.
That candidate, its 859 selected declarations, original fixtures, failures and
remaining obligations stay retained in their existing worktrees.

Owned Source comprises the Python crate and retained original fixture, PEP 420
namespace, exact seven-package `.18` profile, build-input admission helper and
regressions, optional Python packager branch and regressions, Python-only
verifier/retention joins, the installed verifier's optional Python guard, separate
signed-security APT CI step and Python guides.
The workspace adds only the Python member. Scene, Rapier, Server and all other
accepted production code, every accepted test, coverage profile and eight native
inputs retain their behavior and requirements. Accepted Scene, Rapier and Server
production, profiles and native inputs remain byte-exact. The only accepted-test
Source exception is the shared synthetic `SelectedNativeGate.coverage_fixture`:
it supplies the newly required Python admission record, mocks its host recheck
and verifies that the projection reaches each mocked profile. Every existing
test ID, assertion, bound and native-family fixture remains unchanged. No
unresolved Contact or joint-tree implementation is
needed to create and advance the admitted empty world.

Two complete upstream files are included only as raw negative inputs to the
twelfth Python control. `Configuration::set` rejects their nonempty world at the
raw XML gate before calling the SDF loader, creating a Scene or opening resources.
No environmental table, joint factory, associated Scene module or transport is
copied with them. Both are unchanged Open Source Robotics Foundation Apache-2.0
material from gz-sim `71c60db31fddd5c98d2aa689e9a2cccb3548a0a3`:

- `test/worlds/environmental_data.sdf.in`, copied as the same fixture basename,
  1,629 bytes, SHA256
  `d210a344909bcf9c2590a1bede990cb427105b51890d7e722c17189a126b7027`.
- `test/worlds/revolute_joint.sdf`, copied as `revolute_joint_original.sdf`,
  4,319 bytes, SHA256
  `cc1617f11d05aa6187a335b72afe316ce2d84a953ab0e8c126241c0ab5aadde0`.

Their original bytes contain no per-file notices to change. The repository's
existing LICENSE/NOTICE retain the upstream license and OSRF attribution; neither
native input is modified. These data-only copies do not claim either full-world
behavior or qualification.

The maintained installed verifier `scripts/preview_runtime.py` requires the
optional record if and only if Python payload files are present. That branch
requires M77, the selected target/source commit, the two literal module/namespace
roles with matching hashes, positive bounded sizes and `0644` modes, and bounded
library/symbol lists. It preserves the accepted absent-Python path and delegates
complete inventory/hash/notices checks to the existing code. The existing new
negative controls cover missing records, renamed roles and rehashed wrong modes.

The original `ServerConfigTest.test_set_sdf_string` body remains the selected
native counterpart. Ownership, integer admission, runtime refusal, input custody
and package-boundary regression Source accompanies it. The installed lifecycle
consumer is copied from its completed Root/Depth-reviewed correction, including
execution of the admitted verifier bytes rather than an unverified bytecode
cache. Its later run requires a pristine read-only installed prefix and an
external owned watchdog, output bound and actual process reap.
Final declaration and harness counts must come from this candidate's actual
Source; no larger candidate census or successful result transfers here.

Root ran `cargo +1.97.1 update --workspace --offline` once with exit zero.
Independent retained review confirmed 677 accepted package records unchanged,
with no removals, and 684 resulting
records. The seven additions are the Python workspace package plus `pyo3`,
`pyo3-build-config`, `pyo3-ffi`, `pyo3-macros` and `pyo3-macros-backend` at `0.30.1`,
and `target-lexicon = 0.13.6`. Existing registry versions, sources, checksums and
full dependency records remain unchanged; the accepted SDF pin is retained.
The lock SHA256 is
`64057451d54bd83999d885c03bc74f7993f02ef3c7072ba2aac51942b88b325c`.

The saved Source-lock operation took about 1.12 seconds, distinct from its shorter
Cargo-call capture timing. It did not compile or test a product.

Root then captured one `cargo +1.97.1 metadata --offline --locked --format-version=1`
at Source tree `f32281da`: 1,931 files / 55,280,857 bytes. The Cargo call completed
in about 0.51 seconds and the complete operation in about 1.90 seconds. Independent
retained review derived 684 packages and resolved nodes, 19 workspace members and
294 workspace targets. All 293 preexisting targets join unchanged accepted Source
and manifests; only the Python library target is new. This is not a reconstructed
prior Cargo result. Eight fresh Python metadata children completed with stable
pre/post input custody; no product module was imported.

The actual default-workspace PyO3 feature union contains `macros`, `pyo3-macros`,
`abi3` and `abi3-py312` through `abi3-py315`. Those higher aliases are the upstream
compatibility chain activated by `abi3-py312`, not additional admitted Python
runtimes. There is no `auto-initialize` feature. Only system CPython 3.12 remains
supported. This is default metadata, not either profile's resolved graph, a build,
ABI/runtime qualification or an installed-package result. Current documentation
changes preserve the captured code, manifests, lock and target-relative identity;
the actual metadata provenance remains `f32281da`. No metadata is rerun for them.

The completed normal for frozen Source `747ad509` failed after 4613.963 seconds
at the headless `gz-sim-python` region-coverage gate: 885/952 regions, below the
unchanged requirement to exceed 95%. The report is retained; no capacity fault
was reported. Other grouped ratios passed, while final headless/aggregate gates
were not reached. This is not an accepted candidate or a replacement for exact
hosted/official, optional-package and installed-workflow evidence. The correction
below is Source-only and has not been formatted, compiled or tested.

Independent Source review precedes one complete verification cycle. The full
accepted staged hook, both profiles, every existing native interoperability
case, per-crate and strict coverage, local retained DATA, exact hosted and
official DATA, package installation and applicable lifecycle evidence remain
mandatory. This bounded delivery cannot establish broad Python API parity or
complete any of the seven migration stages by itself. Preserve Fuel, frozen
qualification trees and the protected persistent demo.


## Meaningful boundary-coverage correction

Six appended Rust controls preserve all twelve original test bodies and native
fixtures. No production source, feature, dependency, parser policy or coverage
exclusion changes. The earlier frozen `747ad509` report had 467/529 production regions and
418/423 test regions; zeros include ordinary error paths and PyO3-generated
wrapper regions. Generated wrappers are not called unsafely, and no particular
coverage result is predicted from Source.

The new controls test typed SDF version/name rejection after the raw gate,
endpoint-empty names, namespaces, comments/trivia and exact snapshot retention;
valid same-thread busy mutations and foreign-thread precedence; actual loaded
Simulation/Server ownership with overflow and paused non-advancing refusal,
actual WorldControl recovery, and unregistered/aliased World metadata; and all
Python owner entry points, call-shape/type errors and bool-versus-exact-int
admission with subsequent real step and close.

The test-only real-Server helper changes UpdateInfo/paused/ECS inputs before
passing the actual Scene simulation to the existing Server constructor. It adds
no production setters, fake transport or solver behavior. The overflow control
requires unchanged state before any run preparation. The paused control retains
the actual paused tick and recovers through the maintained local-control API.

One test owns one isolated child invocation of its actual unit-test executable.
Only that child alters sys/sysconfig metadata, checks the real extension
initializer's precise Python error classes, proves neither class is exposed on
refusal, restores its metadata and proves successful admission again. The
parent never monkeypatches shared interpreter state or mutates its environment.
It runs maintained profile_process.py in a fresh system-Python main-thread
supervisor for the 30-second timeout, 32KiB child-channel bounds, actual child
exit, partial-output retention, process-group retirement and reap. The standard
timeout command supplies a 45-second supervisor TERM deadline and delayed
15-second KILL fallback. The parent does not assume Python signal handlers can
be installed from a Rust test worker. Existing LLVM_PROFILE_FILE inheritance is preserved. This is embedded
boundary regression Source, not qualification of another interpreter, a new
installed consumer, or a claim of native process/thread shutdown guarantees.

Unreachable-by-contract parsed-world-count guards, fixed network/loader error
closures and host os-release IO failures are not forced by synthetic calls or
host changes. The complete Source batch needs independent review before one
consolidated mandatory verification; the 95% gate and all existing oracles stay
unchanged. Actual results remain unknown.


## Shipping error propagation remains a separate coverage obligation

The completed headless observation for still-frozen `01cfa52c` reports the
crate's combined 1431/1472 regions, including `tests.rs` at 934/943. The five
shipping files alone have 497/529 regions (93.95%). A passing combined crate
gate does not establish shipping-production coverage above 95% or production
qualification. Final qualification must also require strict >95% lines and
regions across all five shipping files, including every PyO3 wrapper, alongside
the unchanged aggregate gate. This batch does not change the classifier or move
tests out of its existing source leaf. The full mandatory normal for frozen
`01cfa52c` finished with actual Root and Git exit zero after 4604.361 seconds,
at commit `40afc77e`. Its retained non-RAW outcome and custody review is clear,
with the shipping-region failure explicitly retained. That ordinary normal pass
is not production qualification. This successor has no new runtime/coverage result.

Two appended controls preserve the complete eighteen-test prefix and all
original fixtures. One constructs the real loaded empty-world ServerOwner,
shuts down its underlying Server before any run/root-clock preparation while
the wrapper still owns Some(Server), and requires the exact propagated Runtime
message `Zenoh world endpoint: root clock preparation unavailable`. It captures
state after shutdown, proves refusal preserves UpdateInfo, all Server counters,
registered world identity and Some ownership, then checks idempotent wrapper
close and terminal None. It exercises real transport failure propagation rather
than manufacturing an Error or invoking a mapping closure directly.

The other uses public `Simulation::new(Duration::MAX)`, unpauses it and passes it
to the existing real-Server test helper. This is the accepted Server private
huge-duration premise. The actual run must propagate `timestamp exceeds the
signed protobuf seconds range` before any core elapsed-time/iteration advance;
step duration, pause state, counters and owned Server remain intact before
idempotent close. No production setter, dependency, fake backend, solver change,
network-configuration error injection or tolerance change is introduced.

These target meaningful shipping error regions; no coverage percentage or gain
is predicted from Source, and test-region counts cannot qualify shipping code.
All original 18 controls, strict >95% gates and pending whole-run findings remain.
Independent whole Source review and batching all available failures precede any
next consolidated verification. Neither the preserved conditional local audit
nor any frozen candidate is modified by this two-file correction.


## Native package drift after the shipping error controls

Frozen `366483ca` ran the required full normal once. Headless recorded 2,252
passes and renderer 1,796, both with zero failures and two ignored; Python ran
546 tests successfully. Its available shipping output is 352/360 lines and
505/529 regions, both above 95%. The run nevertheless failed on exact host Git
admission: expected `1:2.43.0-1ubuntu7.4`, observed `1:2.43.0-1ubuntu7.5`.
Renderer coverage finalization and independent shipping RAW audit did not finish.
The change's cause is unknown; no product qualification or commit is claimed.

This isolated correction requires authentication of its selected fixed native snapshot
and the installed exact Git version, retaining the other 26 package pins, all
five source commits, compiler flags and vendor bytes. It must build a fresh
reference and record new native inputs; the historical SDK is not rewritten or
admitted under a new lock. All 20 Rust controls and Python product code remain
unchanged. Complete metadata, source review and documentation precede the one
required consolidated verification; hosted, shipping and formal gates remain.


## OpenSSL 3 runtime closure for the optional Python module

The frozen `067f1e48` candidate passed its full local normal and independent
retained DATA review. Its provisional five-role release build also completed;
these outcomes remain their original evidence and are not transferred to this
correction. The subsequent package-input collector refused the Python module's
actual `libssl.so.3` and `libcrypto.so.3` dependencies because the closed system
library set omitted both names. This was a packaging-policy refusal, not an
invalid initializer or a request to change Fuel, Rust features or ELF bytes.
Root's retained Python graph (`13-python.stdout`, SHA256 `b4a07456` prefix,
3,331,988 bytes) and the actual five-role compiler-ID set of 416 packages show
`gz-sim-python -> gz-sim-scene -> Fuel 3747086 -> reqwest 0.12.28 (native-tls)
-> native-tls -> openssl-sys`. The inherited Fuel path is a real distro runtime
closure even though the selected Python workflow only admits an empty world.
No dependency, feature, provider or transport is removed to hide it.

The package policy adds exactly `libssl.so.3` and `libcrypto.so.3`, with no prefix
wildcard or alternative SSL major. The existing limits and checks remain:
ordinary canonical `/usr` files; exact hashes, sizes and modes; actual distro
package/version ownership; static SONAME/direct/transitive closure with at most
16 libraries and 128 MiB of system-library inputs; no ELF interpreter, RPATH or
RUNPATH; one valid Python initializer; and unchanged admitted Python ABI symbol
provider/build-input custody. SDK `libgz-*` and `libpython` links, foreign SSL
majors and foreign search paths remain refused. These OpenSSL libraries are
Ubuntu runtime inputs, not Gazebo SDK inputs or bundled interpreter/development
headers. The package still copies exactly the module and namespace; system DSOs
remain external runtime requirements with manifest ownership records.

Three appended synthetic ELF/package-boundary controls preserve every existing
test body. They cover the exact two direct dependencies, a genuine transitive
crypto requirement when only SSL is direct, complete loader and owner/version
records, unchanged packaged two-file/archive/relocation semantics, missing
closure members, foreign SSL majors, and rehashed wrong SONAME/transitive/search
metadata. The fixtures use the existing explicit test-only `/usr` redirection;
they never build or load an extension, claim real Ubuntu ownership, or replace
the required installed runtime evidence.

This isolated Source correction has not run tests, lint, formatting, Cargo,
metadata, an ELF probe, a package operation or a container. Independent whole
Source review and the full required normal/strict-coverage/hosted gates remain
mandatory, followed by actual package/ELF/provenance and clean Ubuntu installed
consumer/lifecycle checks. The frozen `067f` Source, failed collector originals,
unchanged native eight-input SDK domain and every earlier failure remain
preserved. The separate GitHub workflow-authorization blocker is not resolved by
this change; no publication, qualification or acceptance is claimed here.
