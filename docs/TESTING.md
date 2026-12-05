# Test preservation and quality gates

## Acceptance rule

Every retained upstream behavior must pass its existing test semantics. The owner
allows faithful Rust ports of C++ tests while preserving fixtures, assertions,
edge cases, and tolerances, checked against C++ reference runs. New Rust APIs do
not justify reduced coverage of behavior.

The rewrite also requires **strictly greater than 95% production Rust line and
region coverage**, per production crate and for the workspace. The owner's >95%
requirement is enforced for both metrics and each crate. Exactly 95.00% fails. High coverage is necessary, not
sufficient: parity, negative cases, numerical accuracy, lifecycle safety, and
performance gates are separate requirements.

The `integrated-physics` profile checks that the workspace, lockfile and worker binary agree. It retains the local robot, pressure and GPU tests and runs all 1,087 registered port cases, including both distributed cases. The worker is measured in the CPU profile and participates in the renderer tests as a consumer. The separate local package inventory continues to reject distributed sources.

The current implementation and measured evidence are recorded in STATUS.md.
The configured pre-commit hook exports the staged tree and runs strict verification,
including real C++ scenarios. Passing this implemented subset does not establish
complete upstream parity or phase acceptance. Never treat an empty workspace as
100% covered.

The instrumented headless and renderer test profiles use Rust optimization level 1 with debug assertions and overflow checks enabled. A three-case instrumented contact and recovery suite took 399 seconds at level 0 and 46 seconds at level 1 on the local qualification machine. Each profile measures its own compiled objects and records the settings with its evidence.

Both profiles run the support edge, rocking foot, two-support foot, humanoid landing,
gripper catch and wheel traction examples. Headless also runs six foot-contact cases.
The Rust checker compares measured face and edge reactions, reconstructs impulses
during sliding and sticking, and compares fixed and adaptive collision timing at
eight solver calls per tick in both insertion orders. The profile writes the results
to `local-scene-courses/verified-foot-contacts.json`. To reproduce the individual
cases and their motion traces from the repository root, run

```sh
cargo run --locked -p gz-sim-scene --example local_primary_settling -- target/foot-edge --native-opening-edge
cargo run --locked -p gz-sim-scene --example local_primary_settling -- target/foot-face --native-face-pressure
for stroke in 1 2 3; do
  cargo run --locked -p gz-sim-cli --features landing-audit --example support_reacquisition -- target/foot-span --internal-interval-view 62 --survey-stroke "$stroke"
done
cargo run --locked -p gz-sim-cli --features landing-audit --example support_reacquisition -- target/foot-timing --prospective-box-timing
```

Both coverage profiles use Cargo's `--no-fail-fast` so a failing test target does
not prevent the remaining targets in that profile from running. The profile still
fails on any test failure; coverage, assertions, thresholds and required jobs stay
unchanged. Inspect all available failures and batch their corrections before the
next required pass.

## Retained staged evidence

Staged runs retain raw Rust test output and available coverage summaries under
ignored `artifacts/staged/<tree>-<run>/`. Each run has a separate directory and a
`stage-result.json` with the exact tree, `checks_state`, `evidence_state`, file hashes and missing
files. Checks marked `passed` require the child verifier to succeed and the original index to remain
unchanged. Export/preflight failures, child failures and index changes remain
failures. Evidence is separately `complete` or `partial`; missing files never
become complete evidence. A retention error preserves and reports any original
verification failure; a retention-only error also fails the hook. Artifact
presence alone is no acceptance claim. Files outside the exported tree are never copied through links.

## Pinned reference and complete test ledger

P0 builds the selected upstream main commits in an isolated, reproducible
environment. Pin compiler, native engines, assets, environment, GPU/driver where
applicable, and build flags. Fetch repositories by immutable SHA. Preserve a
reference binary/image for differential runs without modifying the local originals.

Enumerate actual CTest targets and expanded gtest cases, not just TEST macros.
Include Ruby, Python, CLI, integration, regression, backend, GPU, performance,
and behavior-bearing example tests. Track disabled cases and platform/backend
conditions. Compare runtime enumeration against the static source inventory.

Each ledger entry needs:

| Field | Content |
| --- | --- |
| Stable ID | Repository, upstream SHA, suite, case, parameter/backend/configuration |
| Source | Exact path/line or symbol and fixture hashes |
| Contract | Behavior, assertions, units, tolerances, prerequisites |
| Baseline result | Pass/fail/disabled/unavailable plus exact command and artifact |
| Migration disposition | Unchanged harness, faithful port, explicit removed scope, or pending |
| Replacement | Rust test IDs or harness adapter and production area |
| Evidence | Rust result, differential result, configuration, commit/tree digest |
| Review | Assertion equivalence reviewer; approved scope decision if retired |
| Follow-up | Owner and task for unresolved issues; no silent exception expiry |

Use one entry for each expanded parameter/backend case or an explicit structured
expansion. CI rejects unmapped cases, deleted fixture hashes, duplicate IDs,
unexplained changed counts, and missing evidence for “passed” entries. Early
milestones can carry clearly pending future tasks; P7 cannot have retained-scope
pending, unavailable, or failing required cases.

Do not mark baseline failures as Rust passes. Investigate them, record any
upstream defect separately, and add corrected behavior only with a reviewed
specification. A new tolerance or corrected fixture needs an explanation and
regression test, not a blanket waiver. A flaky test needs repair or a documented
blocking issue; automatic retries do not convert it into reliable acceptance.

### Cached Zenoh runtime probe after the recorded libc update

The normal path still validates the selected native reference strictly. A stale
probe dependency table is a failure; never edit its original `environment.json`,
probe, SDK installation, vendor files or build caches to make it pass.

For the explicitly recorded M58 libc transition, the unshipped verification
helper can capture one fresh run of the **same** original probe executable:

```sh
python3 scripts/zenoh_runtime_probe.py --reference ORIGINAL_REFERENCE \
  --output NEW_EXCLUSIVE_DIRECTORY --transition REVIEWED_DEPENDENCY_SNAPSHOT
```

Complete implementation, regression Source, documentation and independent review
before Root releases that operation. It performs no download, compiler or SDK
build. Its bounded process must exit 0, be reaped, emit the exact ready line and
pass all old SDK guards, the complete current 24-library map, transport dynamic
identity and separate loader identity. Only the three reviewed libc-family SHA
leaves may differ in an in-memory validation copy; reversing them must recover
the entire unchanged original metadata. That copy alone is never passing proof.
The CLI reaps its owned child on interruption and checks resource floors after
child exit and final persistence. A stopped marker makes the result ineligible,
including when it is a dangling symlink; the original reference stays untouched.

The CLI result is not eligible for selection. After genuine external tool exit 0
and independent retained review, Root records the actual exit separately and
writes a selection manifest joining both immutable cards. The explicit
`GZ_ZENOH_RUNTIME_PROBE_MANIFEST` points to that selection. An empty, invalid,
changed or mismatched override fails; it never falls back to the old record.
The default unset path retains the old strict bootstrap behavior. This attests
current execution of one retained probe, not a rebuilt SDK or general ABI parity.

Profile evidence retains the original environment and the fixed 17-file runtime
proof bundle once per run. Client provenance binds the original environment SHA,
the separate runtime selection and selector Source SHA before and after
compilation. The existing full normal hook, coverage, independent DATA, hosted
CI and release acceptance gates remain required. A probe result qualifies none
of those gates by itself.

### Historical DART replay after the recorded libc update

The historical fixture remains immutable. The default unset dependency selection
keeps its strict eighteen-library map. For the reviewed M58 transition only,
`GZ_NATIVE_DEPENDENCY_SNAPSHOT` selects the exact current snapshot plus retained
whole inventory and actual Root completion. Empty, unrecognized, changed or
inconsistent metadata fails with no fallback. Hash and parse the same bounded,
stable ordinary-file bytes; retain the selected metadata cards before and after.

The in-memory table changes only the known libc, libm and loader SHA leaves;
reversing them must recover the entire historical table. All other fifteen
entries, the compiler/system closure, three C++ inputs, historical header, seven
native modes, numeric records and conditions stay unchanged. Check every one of
the eighteen actual libraries before and after execution; report all mismatches
together with path, expected/observed hashes and observed size or read error.
Mapped libraries must satisfy the same effective table. Keep the separate
`dependency_environment` provenance in `native-result.json`. No fixture rewrite,
SDK rebuild, old failure relabeling or standalone replay is implied: the next
reviewed complete normal performs the actual required native execution.

## Test migration routes

1. **Unchanged upstream harness:** compile the original test against a thin
   adapter where useful. Test the Rust implementation, not the old library
   accidentally left in the link path. Record linkage/provenance.
2. **Faithful port:** retain input/fixture and assertion semantics, including
   exception/error and lifecycle checks. Rust ownership differences can change
   expression syntax; they cannot remove behavioral cases. Review both sources.
3. **Differential runner:** run old and new systems on the same inputs and emit
   canonical observations. Compare values, protocol responses, timestamps,
   ordering where defined, and resource outcomes. Canonicalization must not erase
   meaningful differences.
4. **Explicit removed scope:** classify Bullet/Bullet Featherstone, GUI-only,
   Ogre-internal, CMake-only, and superseded C++ implementation-mechanism tests
   with rationale. Preserve their relevant user behavior through another route.

The release report publishes counts for all four routes and unresolved cases.
It must not say every upstream test ran unchanged unless that is literally true.

## Numerical and sensor validation

Use same-engine differential tests for DART and MuJoCo with pinned settings.
Cross-engine tests assert physical contracts and predeclared error budgets, not
identical trajectories. Compare transforms with consistent quaternion signs and
frame definitions without hiding orientation error. Specify absolute/relative
error and units, time horizon, transient behavior, and statistical confidence.

Add analytic checks: free fall, pendulum, conservation where applicable, inertia
transforms, contact normals/friction, joint motor/limit behavior, wheel odometry,
and IMU gravity conventions. Use property tests for transform composition,
serialization, resource resolution, and degenerate inputs. Fuzz SDF, transport,
image/mesh entry points, and native-engine boundary validation and built-in system activation.

GPU outputs need dedicated tests: known geometric depth/range; calibrated camera
projection; exact categorical IDs for segmentation; distortion/inverse mapping;
bounding boxes; thermal units; clipping and missing returns; sensor frame/timing.
Use tolerances for continuous outputs and approved raster-edge masks where needed.
Do not require bitwise RGB identity between Ogre and Bevy. Do not use an arbitrary
perceptual similarity score as the sole sensor-accuracy test.

Lockstep tests must verify complete observations for each requested step.
Throughput tests check loss policy, sequence gaps, bounded memory, and timestamp
truthfulness. Cover pause, exact N-step, reset, despawn during GPU work, sensor
rate changes, slow subscribers, and cancellation. Software rendering can support
some tests but does not substitute for required GPU qualification.

## Coverage accounting

The verifier instruments owned Rust targets with pinned rustc 1.97.1, merges
their raw process counters with its matching `llvm-profdata`, and exports line
and region counts with `llvm-cov`. Stable Rust coverage supplies the release
gate. Branch coverage remains an optional unstable diagnostic and requires a
separate pinned job.

Compare integer counts, not rounded percentages:

```text
count > 0 AND covered * 100 > count * 95
```

Apply that independently to lines and regions for each production crate and the
whole workspace. Add a changed-production-lines >95% gate to stop an already
large crate hiding new untested code. No crate can borrow another crate's coverage.
Every real file must appear in the report; missing instrumentation is a failure,
not zero executable lines or an implicit exclusion.

Each real profile runs two checks on its own LLVM export. The original whole-file
check remains required. The Rust production audit also checks the workspace and
each crate after classifying source-owned test functions. Both apply the strict
integer rule to lines, regions and measurable changed lines. A new branch with
a zero comparison SHA checks every executable changed candidate selected by the
verifier. Each profile retains its file selection, changed lines, numerical
production report and audit log under its own artifact directory.
[Production audit and attribution rules](../tools/coverage-audit/README.md)

The hosted `verify-core` job runs the full verifier, including both profiles
and their cross-profile source and native-reference checks. A second Ubuntu
runner starts `python3 scripts/verify.py --renderer-companion` for the same
checkout and comparison base. It runs the registered renderer Cargo graph,
software Vulkan course, native clients, worker, protobuf ownership proofs and
both coverage checks. Its artifact starts with `renderer-companion-coverage-`. Either job
can finish and upload its measurements when the other job fails.

Use a checked-in coverage manifest listing production roots, crates, supported
feature profiles, required runners, and explicit exclusions. Allowed candidates
for exclusion: generated protobuf/bindgen output and unmodified third-party code.
Record provenance and generation hashes. Test code/bench harnesses are outside
production metrics. Include handwritten build logic, macro implementations,
adapters, error paths, and native-boundary Rust code when executable and owned.
Do not exclude entire FFI, IO, rendering, or “hard to test” modules.

Additional executable developer tooling gets its own tests and coverage policy;
it must not inflate product coverage. Handwritten C/C++ bridge coverage is
reported separately and should also exceed 95% line coverage where instrumentable.
Unmodified DART/MuJoCo/dependency internals do not belong in the rewrite denominator.
GPU shaders cannot be measured by Rust LLVM coverage; list every shader entry
point and required analytic/image tests separately. Be explicit about this limit.

Required coverage profiles include core/no renderer, every retained physics
adapter, rendered sensors, demand-driven system lifecycle, and logging/transport bindings.
Keep independently useful configurations (e.g. headless TPE and headless DART)
tested rather than compiling only one all-features binary. Features may be mutually
exclusive; `--all-features` is not a universal verification strategy.

Merge raw profiles only for compatible instrumented builds and matching source
revisions. Different OS/toolchain/feature builds may need separate reports.
Calculate a source-level union carefully when valid, but also require each
supported configuration's behavior tests and declared coverage gates. Never average
percentages across reports. A missing backend/GPU profile blocks qualification.

The experimental RENDER-01 verifier declares separate headless and renderer
profiles in `planning/coverage-profiles.json`. It keeps their raw profiles and
reports separate, includes the full simulator core and scene and server crates in the
renderer profile along with `gz-render-scene`, and
requires the actual worker binary and worker-produced raw data. The explicitly
identified test-support package contains only helper fixtures and is not a
production package; it is still built and tested in the renderer profile. No
production source is exempted. A narrowly scoped syn-based check may identify the
renderer crate's declaration-only facade as having no executable code, but only
when the actual GPU module is independently instrumented and passes both coverage
thresholds. An inactive GPU module, unproven facade, missing raw profile, or missing
retained evidence fails the gate.

The GPU scene and server module trees are compiled only with `gpu-batch`. The
verifier checks both against the Rust compiler's dependency lists from the
actual Cargo library artifacts. All GPU-only files must appear in the renderer
report, all shared files are gated separately in both profiles, and any GPU-only
file instrumented in headless fails verification. The renderer also runs the
server's complete native client suite. Headless enables the worker trace test
features so their optional Rust sources and the tests that turn on recording
are instrumented. Release binaries still use Cargo’s normal feature defaults.

The renderer physics suite runs its f64 contact and robot cases on the actual
Mesa llvmpipe Vulkan compute driver. Only the coverage compiler wrapper can
build the explicit software test path. The ordinary Cargo library must reject
the same software selector, even with the test environment active. When a
physical adapter is specified, a separate invocation runs the hardware suite
and retains its own receipt. A software receipt cannot qualify a physical GPU.

The earlier client teardown test counted named `/proc/self/task` entries
immediately after `Drop`. A separate Linux pthread experiment observed joined
threads still visible there (including as running and accepting signal zero),
so that count is not a valid join-completion witness. Teardown controls retain
an immediate zero assertion using a non-owning supervisor lifetime witness and
independently check the exact worker is reaped with pidfd `waitid` using
`WNOHANG | WNOWAIT | WEXITED`; the test never consumes the child. Explicit
shutdown controls also check supervisor join, I/O retirement and child reaping
before dropping the client, so final Drop cannot hide a shutdown regression. A gated
supervisor control tests timeout ownership, and a real stalled worker exercises
forced termination. Uninterruptible kernel/driver stalls can delay final Drop;
no hard deadline is claimed. A caller that retains the witness also retains the
existing Arc allocation until the witness is dropped, but not the client, threads,
child, pipes or live atomic value. The original hosted failure is retained in its CI
record and has not been attributed to a specific interleaving. The separate
`tests/support/render-fixtures/tests/fixtures/pthread_join_proc.cc` diagnostic
can be compiled with `c++ -O2 -Wall -Wextra -Werror -pthread` and run on Linux;
its observation is scheduling-dependent, so an unobserved race is not a pass
or a reason to restore the proc assertion.

The CI renderer run selects Mesa llvmpipe and asserts its CPU adapter identity.
That is software Vulkan evidence only. It does not qualify a physical GPU, and
RENDER-01 remains unaccepted while its simulator integration, independent review,
and complete staged/hosted checks remain incomplete. The earlier local renderer profile predates the scene producer; the expanded
profile must pass independently and does not replace those checks.

## Pre-commit and CI

### Additional M1 native-off configuration proof

`scripts/qualify-rapier-runtime.py` is the additional bounded configuration check
for `gz-sim-cli --no-default-features`. The original headless and renderer
profiles, per-crate/workspace thresholds and changed-line gates remain unchanged.
This check runs exactly the named native-off Scene, Server and CLI integration targets
with the existing owned-crate instrumentation wrapper in its own fresh target
and raw directory. It retains actual Cargo artifacts/features, post-execution
object hashes, source/input hashes, raw profiles, merged data and the complete
unfiltered LLVM JSON/LCOV. It requires the disabled-backend return's actual LCOV
line and a hit code region contained in that exact match arm; a live enclosing
function, gap region or another file cannot substitute for the cold branch.
The actual CLI package and shared-library closure must also exclude native
engines and the C++ SDK. All targeted cases must execute without failure or skip.
Scene and CLI each run four cases; Server runs two. Build-helper cases live in
their owning crates and use the same local `../build.rs` spelling as the existing
native runtime harnesses, avoiding duplicate coverage source aliases. All four
actual executables (the CLI and three test targets) are required and retained.

This is additional configuration behavior and changed-arm evidence, not an
independently >95%-covered native-off workspace. Its unfiltered counters stay
separate; it neither merges them with full-profile counters nor removes cold
code from any existing denominator. Whole required full-profile acceptance
still needs both original reports. The new checker and its source regressions
are prepared only; no native-off coverage result is assumed before execution.

The source integration adds one mandatory call immediately before the unchanged
`coverage(args.changed_lines)`, reducing peak disk use while preserving its gates:

```python
run([sys.executable, "scripts/qualify-rapier-runtime.py"])
```

The qualifier first saves byte-bound executable copies outside its private target,
then removes only that fresh regenerable compilation directory. Actual raw profiles,
LLVM reports, object copies and logs live in `artifacts/coverage/rapier-runtime`,
so the unchanged hosted coverage upload includes them. Staged retention independently
validates every declared artifact and source/input hash, the Cargo object/source
bindings, and the positive line/region proof before marking evidence complete.
Missing or tampered proof prevents a successful staged gate; available failed-run
diagnostics remain partial, with no failure relabeled as a pass. Symlinks and
escaped paths cannot be copied as auxiliary evidence. No old cache or historical
artifact is cleaned. Run this only in the consolidated completed-feature pass;
do not use it as a per-edit build/test loop. This integration remains unexecuted
pending independent source review and the completed M1 feature.

Implement one authoritative check runner in `xtask` (or a small equivalent) used
by both a checked-in `.pre-commit-config.yaml` and CI. Provide a bootstrap command
that installs pinned tools and hooks. Protect main with required checks; local
hooks alone can be bypassed and therefore are not the final enforcement boundary.

The intended interface below is a P1 deliverable, not an existing command:

```text
cargo xtask verify --staged
cargo xtask verify --profile headless-tpe
cargo xtask verify --profile headless-dart
cargo xtask verify --profile headless-mujoco
cargo xtask verify --profile headless-rust-physics
cargo xtask verify --profile rendered-sensors
cargo xtask verify --profile system-activation
cargo xtask verify --release-matrix
```

| Gate | Pre-commit behavior | CI/release behavior |
| --- | --- | --- |
| Formatting | rustfmt and relevant native/shader formatting check | Same check on committed tree |
| Lints/build | Clippy with warnings denied on affected valid profiles; deny unsafe outside approved boundaries | All supported profiles; rustdoc/doc tests; dependency-direction checks |
| Unit/integration tests | Affected crates and transitive consumers; no tests skipped silently | Full Rust suites and required platform/backend matrix |
| Existing-test parity | Mappings plus applicable parity cases for affected behavior | Full retained baseline suite and ledger reconciliation |
| Coverage | >95% line/region for affected crates/profiles and required workspace evidence for exact staged tree | Full per-crate/workspace/profile thresholds and changed-line gate |
| Policy | Manifest, fixture, forbidden-dependency, and exclusion changes flagged for review | Required reviewer approval for policy exceptions and scope changes |
| Performance | Fast deterministic regression probes when hot paths change | Dedicated hardware comparison for relevant changes and full release workloads |
| Native/GPU | Required local runner or exact-tree evidence from designated runner | Mandatory real-backend/GPU jobs; unavailable is not success |

`--staged` must verify the staged snapshot in an isolated directory/index export,
not unstaged local edits. Reuse cached results only if keyed to the full source
tree, lockfiles, toolchain, features, native libraries, test data, and runner
identity. If required GPU/native coverage cannot run locally, the hook may submit
the staged snapshot to a designated runner and require authenticated evidence
for its digest. Until that mechanism exists, strict verification requires a
properly equipped machine. Do not silently downgrade it to CPU-only coverage.

Keep documentation-only checks proportionate: validate docs/manifests and reuse
unchanged-code evidence by verified code digest when implemented. Required
production coverage remains enforced; documentation does not exempt code changes.

CI must test the checks themselves during P1: exactly-95 and below-95 data fail;
missing crate/profile/instrumentation fails; stale evidence fails; a weakened
assertion/removed mapping is detected or review-blocked; backend failure fails;
partial staging cannot validate different source. No `continue-on-error` on
required jobs, unpinned “latest” tools, or ignored exit codes.

## Review and release evidence

Automation checks syntax, counts, test results, and forbidden dependencies. A
reviewer checks human-readable code/comments, semantic equivalence, meaningful
assertions, appropriate abstraction, and unjustified custom algorithms. No
automatic “human style” score can replace that review.

Archive machine-readable test results, coverage JSON, missing-line reports,
feature/runner metadata, differential outputs, and exact commands against the
release commit. Record failures and unrun work plainly. Only a complete required
matrix supports a release acceptance claim.

## Staged verifier Git context

The parent hook retains its Git context when selecting/exporting the intended
index and checking that the index stayed unchanged. The exported verifier removes
only the repository-local environment keys reported by `git rev-parse
--local-env-vars`. Otherwise a real worktree hook's absolute GIT_DIR and alternate
GIT_INDEX_FILE can redirect child Git commands into the caller's repository.
Reference/build settings, coverage configuration and nonlocal Git settings remain.

A real temporary-worktree commit regression exercises this boundary with an
alternate index, unstaged changes and a path containing spaces. Its exported child
creates normal and bare Git repositories after proving local keys are absent.
The test checks intended committed bytes, caller HEAD ancestry, ordinary-index
bytes, core.bare, unstaged content and preserved reference/global configuration.
The unchanged wrapper fails this regression on leaked Git keys; the fix preserves
all original coverage/native checks. No simulator repository corruption has been
observed; this closes the same boundary defect found in another repository's hook.

The parent exports through a private Git index and checks every staged blob,
executable flag, symlink target, directory and path before starting the child.
Export-ignore attributes cannot hide inputs. Checkout filters that alter bytes
cause an explicit failure rather than verification of different code. The caller's
selected index remains untouched. Generated coverage metadata lives outside the
exported source directory, so a tracked changed-lines.json cannot be overwritten.
Tests exercise the real worktree hook with export-ignore and that filename, then
check raw roundtrips, checkout conversion and deliberate byte/mode/type/path errors.

The Ubuntu 24.04 hosted job temporarily enables user-namespace capabilities for
the process-limit controls, then restores the prior AppArmor kernel policy in an
always-run cleanup step. Ubuntu documents this restriction and its kernel switch
in the [24.04 release notes](https://documentation.ubuntu.com/release-notes/24.04/).
The real `unshare -Ur true` check and all process-exhaustion assertions remain
mandatory; an unavailable namespace still fails the job.
