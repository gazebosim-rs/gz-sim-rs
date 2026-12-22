## R25 release-blocking CI correction

Current simulator jobs have a finite 60-minute fault watchdog. The 45-minute
complete-cycle target remains a performance goal; report actual queueing, cold
builds, retries and audits. Inherited deadlines and cleanup reserves still apply.
Historical aggregate/recovery proof windows retain their original 44-minute
limits. A timeout remains a failure. Build-only caches never replace exact-source
test or coverage evidence. See [the R25 contract](R25_EARLY_SYNTAX.md).

# Current delivery: R25 early syntax admission and next release

R24 is accepted at Main `3870c87848175a87d776c79b403650a0ae282647`.
The owner authorized completing the next release with R25: reject malformed owned
Python at the start of the existing final verification cycle, before expensive
Cargo/test/coverage work. Check exact staged/exported bytes, retain all existing
gates and six staged-reuse regression suites, and do not broaden historical
reuse permissions. See [the R25 contract](R25_EARLY_SYNTAX.md). Complete implementation,
regressions, documentation and independent Source review before final checks.
Integrate the separately owned walking release from actual reviewed evidence;
do not mutate or duplicate active frozen qualification. Reuse eligible evidence,
finish applicable package/install/application proof and normal publication, and
report inclusive time honestly. Preserve Fuel, the live demo and all evidence.
Workspace WORK_LOG.md records current operations; historical checkpoints follow.

## R24 workload-group placement

After the unchanged longest-estimated-work assignment, map logical shard labels
with CLI `[0,1,2,3]`, primary `[0,2,3,1]` and scene `[0,3,1,2]`. These bijections
keep auxiliary shard zero and each group's complete unit/cost multiset unchanged.
Producer, finalizer and independent audit must agree on exact ownership; missing,
duplicate, substituted and wrong-owner evidence still fails. Keep the same
process limits, ordered unit rosters, assertions and coverage. Complete regression
source and independent review before one consolidated cycle. Compare actual
workflow/producer timings; sums of overlapping unit times are not elapsed time.
See [the R24 contract](R24_GROUP_PLACEMENT.md).

## R23 pressure scenario partition

Qualification uses nine explicit pressure cells under the existing two process
slots, preserving all 27 physical scenarios and exact cold/reset comparisons.
Legacy aggregate tests remain available manually but are not run alongside cells.
CPU leases cover worker lifetime; case completion must not release extra slots.
Receipts retain exact case membership, commands, channels, binary/source identity
and RAW closure. See [the R23 contract](R23_PRESSURE_CELLS.md). Complete the whole
implementation and independent review before tests; report measured wall time
without summing concurrent case durations.

# Test preservation and quality gates

## CI finalization timing

R21 records fixed-label `GZ_CI_STAGE_TIMING` JSON lines in existing verifier logs.
Use them to distinguish input authentication, object decoding and validation,
RAW merging, coverage exports and audit work. Selected archive counts describe
the actual deduplicated workload; R19/R20 selected only shard 0 per profile.
Nested stages overlap, so do not sum every line as total wall time. Workflow
downloads and artifact uploads remain separate job-step timings.

These records are diagnostic observations, not qualification receipts or passing
tests. `returned` means the timed block returned; `raised` means it propagated an
exception. A nonzero child result still fails at its existing acceptance check,
even if its invocation returned normally. No timing value replaces an
identity, provenance, coverage, resource, deadline or cleanup check. Compare full
cycle time as well as individual stages, and do not infer a controlled speedup
from different hosted runners. See [the R21 contract](R21_AGGREGATION_TIMING.md).

## R22 streaming object decode

R22 replaces the intermediate expanded tar with bounded binary streaming through
the maintained process supervisor. The archive digest is still checked before
decoding, and every extracted member retains its exact size, mode, content hash,
ELF and logical-owner checks. Expanded-byte accounting includes metadata and
padding, not just object payloads. Complete tar closure, decoder EOF and zero
exit are separate requirements; parser completion alone is not success.
`object_stream_decode` includes overlapping decompression and extraction, nested
inside `selected_object_decode`. Do not add those two durations. If a failed
consumer cannot retire within its cleanup allowance, its exact workspace is
preserved and the operation fails; unrelated owned workspaces still clean up.

Regression source covers binary preservation, stderr pressure, output limits,
parser failure, cancellation, live-child timeout after EOF and malformed archive
closure. Tests run only after the complete implementation/documentation batch and
independent review. Compare the outer selected-object-decode stage against R21's
219.309-second core measurement; report observed improvements or regressions and
runner variation honestly. See [the R22 contract](R22_STREAMING_OBJECT_DECODE.md).

## Verification duration and unchanged evidence

For current delivery, 45 minutes is a performance goal, not a total stop deadline
(owner clarification, 2026-12-17). Each newly started job and operation keeps a
finite watchdog; an active watchdog is never extended. Report setup, cache I/O,
builds, tests, audit, evidence retention, retries and cleanup honestly. A failed
or timed-out attempt remains failed.

The exact recovery branch `review/r15-job-deadlines-20261217` uses explicit
workflow dispatch; its initial push does not start another producer run. Main
push qualification and unrelated branches remain enabled.

Local R15 source-only qualification reuses authenticated passing product checks
for unchanged product/compiler/coverage inputs. Hosted recovery 50102340445
revealed missing executed child-binary bodies in the original shard artifacts.
Those original test passes remain evidence, but cannot complete aggregation.
Fresh hosted producers must retain the complete runtime-object closure before
strict coverage aggregation and independent hosted audit can pass. Package/application evidence
is not invented for this source-only change; the existing package-bearing reuse
path retains all of its requirements.

R16 changes product Rust and requires fresh affected product qualification. Reuse the
warm compiler cache, not R15's source-only result shortcut. Prepare the maintained
auditors before final verification; derive expected local and hosted summary rows
separately from their complete execution rosters. Retain all tests and gates.

## Acceptance rule

Every retained upstream behavior must pass its existing test semantics. Faithful
Rust ports preserve fixtures, assertions, edge cases and tolerances. The owner
cancelled C++ interoperability on 2026-12-05: no C++ API/ABI, client SDK or native
C++ process qualification is supported. Retained language-neutral wire exchange
and negative controls follow [WIRE_INTEROPERABILITY.md](WIRE_INTEROPERABILITY.md).
Cancelled C++-specific obligations are retired scope, not passing tests; preserve
their original evidence and failure status in frozen originals and Git history.
The expanded owner instruction removes all owned C++ source and dedicated C++
infrastructure, including unsupported CLI tombstones and callable historical
benchmark implementations. Captured goldens, attribution and recorded source
hashes stay intact. New Rust APIs do not justify reduced
coverage of retained behavior.

The rewrite also requires **strictly greater than 95% production Rust line and
region coverage**, per production crate and for the workspace. The owner's >95%
requirement is enforced for both metrics and each crate. Exactly 95.00% fails. High coverage is necessary, not
sufficient: parity, negative cases, numerical accuracy, lifecycle safety, and
performance gates are separate requirements.

The current implementation and measured evidence are recorded in STATUS.md.
The configured pre-commit hook exports the staged tree and runs strict verification,
including retained wire, physics and lifecycle scenarios. Passing this implemented subset does not establish
complete upstream parity or phase acceptance. Never treat an empty workspace as
100% covered.

Both coverage profiles use Cargo's `--no-fail-fast` so a failing test target does
not prevent the remaining targets in that profile from running. The profile still
fails on any test failure; coverage, assertions, thresholds and required jobs stay
unchanged. Inspect all available failures and batch their corrections before the
next required pass.

Both instrumented Cargo test profiles default to optimization level 1 with debug
assertions and integer overflow checks explicitly enabled, plus 16 codegen units.
Coverage commands use exact versioned Cargo package overrides at level 2 for
`gz-physics-rapier:1.3.0`, `gz-physics-multifidelity:1.3.0`,
`gz-physics-xpbd:1.3.0`,
`rapier3d-f64:0.36.1`, `parry3d-f64:0.31.1`, `glamx:0.3.1`,
`glam:0.33.12` and `libm:0.2.16`. Other locked versions, including other glam
versions, retain the default. The same overrides reach preparation, grouped test
execution and coverage course builds. Ordinary and release commands are unchanged.

The checked-in contract, producer environment/evidence, aggregate admission and
independent auditors bind the exact policy. Each profile retains actual locked,
offline Cargo metadata; admitted test/program coverage objects bind their Cargo
package ID to its name/version and one required optimization level. They cannot
accept either level interchangeably. Cargo's host build scripts, proc macros and
their dependencies retain their separate existing build policy. Cargo 1.97.1's
artifact JSON has no codegen-unit field; the native two-member Cargo regression
checks actual rustc flags for default 1/named 2 and codegen 16, runtime numerical
safety, fresh pass/fail and RAW despite restored compiler binaries.
Every retained workload, numeric oracle and strict coverage threshold is unchanged.
Uniform opt2 targeted the earlier 15–16 minute pressure bottleneck, but compilation
became dominant. The later codegen256 attempt built headless in 13m29s and renderer
in 17m25s and still exhausted the shared budget; it established no throughput pass.
The mixed policy targets compilation while retaining selected numerical kernels
at opt2. Generic math may be instantiated in its caller, and CLI/core/scene/Bevy
per-tick work remains opt1; neither pressure runtime nor complete throughput is
proven by selecting those dependencies. The full cold-build/runtime tradeoff
requires final measurement. Workloads and deadline limits are unchanged.
The compiler-cache namespace retains the historical layout-2 compatibility salt
for the coverage contract. Changing a package optimization level therefore keeps
unaffected compiler products available; Cargo's own unit/profile fingerprints
rebuild the affected package and dependents. This salt is not a current Source
hash: the complete current contract is still authenticated by the profile gate,
actual Cargo artifact profiles and all evidence readers. Compiler, platform,
manifest, lockfile, wrapper and global flag changes retain their existing namespace
separation. A native regression checks legacy-key compatibility, actual affected
recompilation and unaffected reuse, numerical safety and fresh pass/fail counters.
No Cargo fingerprints or build-product timestamps are rewritten. All rebuilds,
cache I/O and setup/cleanup consume the same deadline. Earlier profile evidence
cannot qualify the changed policy, and no warming or retry is excluded from timing.

The root manifest and lockfile also retain their071 compiler-storage identity
only for the exact owned21-package1.2.0→1.3.0 version-only change: reversing those
version lines must reproduce both complete historical byte hashes. Dependencies,
features, profiles, external packages and every other byte retain actual hashing.
Cargo still reads and fingerprints the unchanged actual1.3 manifests/lockfile and
rebuilds affected units; current Source and all fresh checks remain mandatory.
This projection adopts no test result or prior product qualification.

Scene integration targets share eight suite compiler units while the maintained
executor selects each original module in a separate fresh process. Original test
bodies, case names, standalone targets and numeric/coverage oracles remain inputs
to the full Source and roster gates. This layout change has not yet demonstrated
whole-cycle throughput.

The scene manifest alone has a narrow compiler-storage compatibility projection:
`autotests=false` and unique explicit integration-test name/path tables may change
without discarding compatible libraries, only when every other parsed manifest
field exactly matches the authenticated pre-suite baseline. Unknown target keys,
foreign paths, changed dependencies/features/package/build/lib/example/profile
semantics and other manifests retain their actual hash and namespace separation.
The projection never substitutes a historical manifest for Cargo or Source/evidence
authentication; Cargo fingerprints all actual test targets. No build product,
fingerprint, source timestamp or passing test result is adopted by this projection.

Build caches retain selected expensive compiler executables as well as libraries. A cache hit is
never a test result: Cargo validates the current graph, every retained test runs,
and each run writes fresh RAW counters and evidence. Executable selection is
deterministic and bounded to 3 GiB per coverage role and 256 MiB for ordinary
checks. Priority executables are selected first; eligible nonpriority executables
fill the remaining byte budget in deterministic order. Other executables are omitted only from the archive and rebuilt by
Cargo. No physical compiler product or evidence is deleted. This bounds additional
cache cost; additional executable reuse begins only after a successful new cache
save, and its timing still requires actual measurement.
CI saves checkout timestamps
with each tracked file's content digest and Git mode. Before verification snapshots
are taken, only byte-and-mode-identical files in the mutable hosted checkout may
recover their saved timestamps. Changed or new files cannot inherit old times and must be newer than the
previous post-build context publication;
unsafe, mismatched or incomplete records refuse restoration. Frozen qualification
trees are never changed. The first cache miss and all cache I/O count in the budget.

Local staged verification now exports fresh Git-index bytes to one stable, disposable
path inside its admitted compiler namespace. The existing guardian must still hold
the exclusive cache lock. An existing export is refused; no unknown leftover is
adopted or removed. Exact Git blobs, modes and physical paths are checked before
unchanged input timestamps can be restored, using the same internal timestamp
logic as CI. The public CI entry point still requires its authenticated mutable
Actions checkout. Stable paths also preserve actual absolute protobuf watches and
compile-time manifest directories; timestamps alone did not address those inputs.

After the child returns and original evidence is retained, all staged inputs are
checked again. Only this operation's owned export is cleaned up, then completed
compiler-input times may be published. A reaped nonzero child remains failed;
an unreturned child leaves its export for inspection and publishes no context.
Changed or newly tracked input must postdate the previous completed publication.
Fresh RAW counters, tests, strict coverage and independent audits always run.
The first stable-path adoption is cold and counts inside the original deadline;
subsequent reuse and whole-cycle timing require actual verification.

The protobuf generator also watches its whole schema directory. File-only timestamp
restoration left that directory newer after checkout, a source-supported cause of
unnecessary rebuilds; it is not established as the only cause. Existing schema-1
cache records can now derive directory times from the latest authenticated prebuild
schema-file time, only when the exact canonical schema roster, manifest, policy and
generator remain unchanged. The current physical file/directory closure must match
that roster with safe ownership, types and modes, before and after normalization.
These are derived times, not observed historical directory modes or times. Changed
or incomplete canonical inputs skip directory normalization; undeclared physical
entries refuse it. The whole-directory watcher and fresh generated-schema audits
remain mandatory. A native Cargo regression checks actual warm freshness and
changed, removed and unexpected inputs. System-tool times, Cargo fingerprints and
build outputs are not rewritten. End-to-end timing remains unproven until the final
verification cycle completes.

On Linux hosts with at least four available CPUs, coverage first prepares the
serial-transfer pressure executable with the same package selection, features,
compiler wrapper and profile settings as the complete build. An owned immutable
copy runs the two unchanged pressure courses while Cargo builds the remaining
targets. On four-CPU hosts using the default four build jobs, Cargo's existing
GNU FIFO jobserver shares exactly four slots: one implicit Cargo slot and three
tokens, with two tokens leased to pressure. Each token returns only after the
maintained owner reaps that pressure child, allowing Cargo to grow from two to
three to four jobs instead of retaining two jobs after pressure finishes. The
owned0600 FIFO is identity-checked and removed after all jobs retire; foreign
jobserver flags are refused. The capability reaches only the compiler command,
not runtime/discovery contexts. Other allocations retain the existing policy.
This uses no additional runner or watcher. The full build must reproduce
the exact early Cargo artifact identity and executable bytes. All pressure cases,
fresh RAW and original transcripts are required; they are not executed a second
time later. Smaller hosts retain the existing sequential preparation path. This
removes the complete-build barrier before long pressure execution; its net
benefit and build-contention cost require the final timed cycle.

The auxiliary Rapier/TPE and RGB tests use the same optimized test policy as the
coverage profiles, including debug assertions and overflow checks. Their CPU and
RGB Cargo graphs run sequentially in the admitted headless compiler lane. Each
finishes its tests, RAW export and immutable executable copies before the next
feature graph builds. The wire course uses the saved CPU executable and finishes
before headless coverage starts. Local ordinary checks and renderer coverage
start independently in their separate lanes; only headless coverage waits for
those auxiliary checks. Stable wrapper publication is atomic and content-addressed. Standalone
qualifiers without an admitted cache retain private disposable build directories.
Retained cache records explicitly state that the target was not removed and bind
locked Cargo metadata, exact package optimization levels and wrapper identity.

On at most four available CPUs, the three existing CLI example families
(`local_robot_foundations`, `terrain_walk`, `walking_robot`) expose each actual
libtest case directly to the existing shared four-process admission budget.
The prepared executor interleaves their case queues with the remaining CLI roots;
no serial parent consumes a slot while hiding another child queue. Each case uses
its original exact-case arguments, Cargo working directory, environment, provider
bindings and fresh RAW prefix. Actual all/ignored listings and per-case rows remain
retained for independent roster checks. Hosted matrix shards additionally expose `serial_transfer` cases, keeping local
unsharded execution unchanged. Each within-test simulation, reset, repeat and
concurrency oracle stays intact.
Other original modules retain their process boundaries. Larger-host local execution remains unchanged. Explicit requests and
original ownership, deadline and cancellation guards remain. The fixed 60-second wire course and every positive physics workload are
unchanged. Early validation avoids running physics for already invalid inputs.
The effect on complete cold and warm verification still requires measurement.

Primary test executables also use the existing prepared Cargo-context executor.
Runtime discovery preserves each package's working directory, environment, binary
providers and test arguments. Every prepared root executes exactly once with fresh
RAW counters. Measured expensive primary roots run first, within the shared process
admission limit; this changes scheduling, not the test roster or numerical work.
The completed prior cycle took 25m33s locally and failed during final processing;
the new scheduling has not yet established a successful complete duration.

## Hosted verification budget and build cache

The simulator workflow uses fifteen physical jobs on standard `ubuntu-24.04`
runners. `verify-ordinary` runs format, both Clippy configurations, documentation,
Python and ordinary hardware rejection checks. Each of `verify-core-inputs`,
`verify-core-renderer` and `verify-renderer-inputs` has four matrix shards, with
fail-fast disabled. These are respectively the headless core, renderer core and
independent renderer companion cohorts. `verify-core` aggregates ordinary and
both core cohorts; `verify-renderer` separately aggregates the companion cohort.
All fifteen jobs are required for acceptance. Local staged verification remains a
complete unsharded run.

Each coverage producer prepares the complete canonical Cargo graph. Deterministic
partitioning assigns each execution unit to exactly one shard in its cohort.
Discovery, ignored-case decisions, Cargo runtime context and fresh RAW ownership
remain authenticated. A successful shard is provisional execution evidence, not a
coverage pass. Final aggregation requires all four disjoint, complete shard rosters,
matching Source/compiler/graph identities and successful ordinary proof where
applicable. It merges the actual LLVM RAW counters against matching native
objects, exports coverage, and applies unchanged strict workspace, per-crate and
changed-line gates once. Coverage percentages and region maxima are never summed.
Auxiliary checks have an explicit owner in the core union. The companion cannot
borrow execution results from the core cohort.

Shard zero retains the full compiler graph and saves the shared cohort's compiler
cache. Each follower retains its executed test roots and non-test compiler
executables, including CLI subprocesses. Aggregation authenticates each shard's
physical binaries independently, including split test roots, while requiring
matching compiler metadata. Both renderer cohorts restore the canonical
`verify-core-renderer` compiler-cache namespace, including compatible legacy
renderer fallbacks. Only core-renderer shard zero admits and saves this shared
cache; the companion remains a read-only consumer and still executes its own
complete disjoint test roster. Ordinary and headless cache namespaces stay
distinct. The hosted object transport is separately bounded to 1,500
regular objects, 512 MiB per object, 16 GiB expanded and 8 GiB compressed per
profile. Native tar and zstd level 1 avoid expensive recompression; exact numeric
members exclude links and escaping paths. Finalizers use these authenticated
objects without rebuilding the compiler graph. Transport originals remain in
hosted producer artifacts with identities and provenance. Final coverage artifacts
exclude derivative object bodies, preserving the coordinator's existing proof
allocation. The independent final reader authenticates transport metadata and
object digest bindings; it does not claim to independently download and rehash
the remote object bodies. No paid runner or additional local compiler cleanup is
introduced by this matrix. The coordinator caps the final core ZIP at 2 GiB and
the companion ZIP at 1 GiB, plus 256 MiB Source and 16 MiB job logs: 3.266 GiB
total within its existing 4 GiB write allocation. Each decoded ZIP remains
bounded to 4 GiB in shared-memory scratch with live free-space guards. Exceeding
these bounds fails; it does not discard evidence or extend the deadline.

Every job's first step authenticates its workflow run before checkout, derives
one UTC deadline from `run.created_at + 44 minutes`, and converts the remaining
time to its local monotonic clock. Queue and setup time are already consumed;
children cannot renew the budget. The deterministic profile directory is
`profiles-ci-<run_id>-<attempt>` across producers and the aggregator. Job timeouts
are 44 minutes. The coordinator cancels pending work at 43 minutes 59 seconds and
retains a final cleanup interval inside its 44 minute 59 second bound. Static
GitHub setup, artifact and job timeouts alone are not a workflow-wide deadline;
external queues, provider stalls and network availability cannot be guaranteed.
Timeout, cancellation, incomplete evidence or failed checks remain failures,
never evidence of successful verification within the owner’s 45-minute allowance.

The ordinary job uploads `ordinary-verification-<id>-<attempt>`. The twelve
coverage producers upload `core-headless-inputs-shard<N>-<id>-<attempt>`,
`core-renderer-inputs-shard<N>-<id>-<attempt>` and
`renderer-companion-inputs-shard<N>-<id>-<attempt>`. The final artifacts remain
`render-coverage-<id>-<attempt>` and
`renderer-companion-coverage-<id>-<attempt>`. All fifteen originals are required.
Finalizers download exact artifact names into separate shard directories with
pinned native Actions. Producer index digests use distinct matrix output names,
so one shard cannot overwrite another's trusted output. The ordinary guardian
digest binds actual zero exit, return/reap, full before/after Source identity and
its original file manifest. The core retains that proof under
`verification/ordinary/`.

The two final ZIPs remain the independent DATA download inputs. They preserve
original shard indexes and execution provenance, with explicit deterministic RAW
relocation to avoid process-ID collisions. Original channels are not rewritten.
The reader authenticates current API run/attempt/job/artifact identity, trusted
index digests and each retained original byte before accepting the complete union.
PR API head SHA and checked-out merge Source SHA remain distinct and bound.

Every branch push remains gated; same-repository PR events reuse their branch's
push gate rather than duplicate it. Fork PRs retain the full gate and the existing
checkout semantics. Workflow-level same-ref concurrency cancels stale runs
without cancelling sibling jobs. Cancellation requests bounded owned-process
cleanup; namespace restoration and partial upload are attempted, and their
actual outcomes must be retained.

Main push jobs may reuse only an earlier successful review-branch push for the
identical commit and repository. All fifteen unique physical job roles must have actually
executed their verifier successfully and all fifteen original attempt artifacts
must be unexpired. Original completion must strictly predate Main creation;
equal-second timestamps or other uncertainty run the complete graph instead.
Review jobs cannot reuse, so proof cannot become transitive. Reuse explicitly
names the original run and states that no checks executed in the Main job.
Only the optional one-minute metadata lookup may fail without failing a gate;
its missing output falls back to full verification. Aggregate input authentication
is mandatory and fails closed. Normal hooks and exact-commit qualification remain
required before promotion.

R20 retains a single metadata-lookup clock across requests and retries: the earlier
of 30 seconds from lookup creation and the enclosing operation deadline. A GET
may make at most three attempts, with 0.25s and 0.5s backoff, only for HTTP
500/502/503/504, timeouts, reset/aborted connections or temporary DNS failure.
HTTP 429 is classified as rate-limited and fails immediately; no Retry-After
policy is inferred. Other HTTP errors, TLS/certificate errors, redirects,
malformed/oversized responses and rejected proof are not retried. The 8 MiB
response cap and five-second maximum socket idle timeout remain. Socket timeouts
and late-result vetoes do not replace the enclosing hard process/job watchdog.

Mandatory failures retain a literal diagnostic category (for example
`api_transient_exhausted`, `run_identity`, `job_interval` or `artifact_interval`)
without request URLs, credentials, response bodies or arbitrary exception text.
Unexpected malformed metadata is `metadata_invalid`. Optional Main lookup still
falls back to full checks; mandatory authentication never falls back to success.
A successful retry must pass every original identity/provenance check. This does
not diagnose the original suppressed R19 failure or permit mixing attempts.

Pinned upstream cache restore/save steps retain only Cargo registry/git downloads
and the owned `GZ_VERIFY_BUILD_CACHE` compiler lanes. Keys bind the compiler cohort,
OS/architecture, pinned compiler and actual native/image fingerprint, manifests,
locks, configuration, instrumentation wrapper and profile contract. Cargo still
checks its fingerprints; all tests, graphs and RAW are fresh. Never cache RAW,
coverage evidence, passing status, Python environments or qualification results.
Optional saves retain the existing v1 path lists and cache version. R19 makes
the existing core-renderer key canonical for both renderer cohorts; legacy
renderer keys are restore-only, with no duplicate companion writer. The
trusted completed guardian records its selected compiler namespace; admission
binds that canonical owned direct child to the job's cache base. Save-only GNU
`TAR_OPTIONS` names one fresh owned 0600 exclusion list under that namespace.
The bounded list excludes other 64-hex namespaces and final ELF executables in
current lanes' `debug/deps`, `debug/examples` and direct `debug` outputs. Compiler
`.rlib`/`.rmeta`/`.o` (including executable-mode objects), proc-macro `.so`,
`debug/build` scripts,
Cargo downloads and other current compiler metadata remain cached. The list
excludes itself and any strictly validated older owned 0600 control lists; repeated
admission preserves those originals and never applies their contents. All
original files remain in place with unchanged bytes/modes.
Native compressed GNU-tar controls verify both omitted executables and retained
compiler products, registry sources and original bytes.

Admission refuses foreign tar options, unknown base entries, symlinks, unsafe
ownership/modes and ambiguous paths. Scans are capped at 200,000 entries overall,
50,000 per directory, 1,500 final executables and 20 seconds while retaining strictly
more than 120 seconds for saving. Exclusion content is at most 512 KiB; the single
`--exclude-from` option is at most 32 KiB, avoiding a large process environment.
Only safe absolute ASCII paths without whitespace, quotes, backslashes or glob
metacharacters are accepted. Save-only `ZSTD_CLEVEL=1`, the two-minute save cap,
v1 path lists/cache version, five-minute restore cap and original shared
deadline remain unchanged; renderer keys use the canonical namespace above.
The companion restores compatible renderer products
but does not upload a duplicate compiler cache. Existing full-base v1 archives
remain restorable. Cargo validates restored executable fingerprints; all tests,
RAW and qualification evidence remain fresh. Current executable admission uses
6 GiB for headless, 8 GiB for renderer and 256 MiB for ordinary, retaining the
current completed graph and existing priorities. Earlier retained measurements
reported 5,391,636,545 compressed bytes and a prior pair of 6.78 GB renderer
archives; those are historical observations, not the current cache footprint.
The R18 inventory instead contained three simulator archives totaling 9.57 GB,
including two approximately 3.26 GB renderer archives. Old R17 entries were
absent despite compatible fingerprints; the cause of that turnover is unproven.
R19 avoids the duplicate renderer write for future generations. Existing entries
are not deleted, so immediate total-size reduction, quota fit and complete-cycle
improvements must be measured rather than assumed.

A same-repository review ref may start a fresh `workflow_dispatch` qualification.
Its authenticated API `created_at` anchors the same 44-minute original deadline;
ref, head SHA, repository, attempt and all fifteen fresh gates remain required.
Manual dispatch does not reuse a prior success or renew an expired rerun clock.
Changed-line coverage uses the committed parent (`HEAD^`) when available; a
missing comparison base checks all Sources. It does not depend on a mutable
Main branch.
A later Main push may reuse a fully successful prior review push or dispatch only
through the existing exact-SHA, fifteen-role, original artifact, expiry and
completion-before-Main checks. The dispatch itself always runs fresh gates.
A failed check remains failed even when compiler products can be saved.

The restore action has a five-minute maximum within the shared 44-minute
workflow window, including download and unpacking. The 2026-12-15 R14 attempt's
6,045,532,817-byte renderer cache exceeded the former two-minute step before
any tests ran; that attempt remains failed. Restore time consumes the existing
window and does not renew the work cutoff, setup budget or qualification gates.
The exact role/recipe/commit cache key remains primary. A same-role fallback
may restore older recipe hashes only within the identical platform, pinned
compiler and native/image fingerprint. The independent renderer may additionally
restore core-renderer compiler products: both select the identical renderer
build namespace, instrumentation and flags, then execute their full tests and
write separate fresh RAW and evidence. The inner build-cache namespace still
binds manifests, locks, Cargo configuration, instrumentation wrapper, profile
contract, compiler and flags; incompatible inputs select another target.
Trusted pushes may optionally save compiler products after a fresh guardian
records its owned child returned/reaped with typed exit 0 or 1 and exact current
Source/command/deadline binding. Orderly inner budget failures remain failed but
can retain compiler products. Outer timeout, signal, unknown completion, forks,
external cancellation and reused qualification cannot admit saves. Optional
cache admission requires more than 120 seconds remaining; cache-save failure is
nonfatal only to that compiler-cache step and cannot change failed gate status.
The optional cache-save action has a two-minute maximum inside the same common
clock; a save timeout never changes an unsuccessful qualification into a pass.
The four producer role definitions with an explicit `--ci-run-name` give their
child a cutoff 150 seconds before the unchanged outer deadline. The extra 30
seconds allows original evidence upload before optional cache admission. Local
normal verification and the CI aggregate retain their 120-second child reserve;
failed checks remain failed even when their compiler products can be retained.

Official pinned action contracts: [cache 4.3.0](https://raw.githubusercontent.com/actions/cache/0057852bfaa89a56745cba8c7296529d2fc39830/action.yml)
and [download-artifact 4.3.0](https://raw.githubusercontent.com/actions/download-artifact/d3f86a106a0bac45b974a628896c90dbdf5c8093/action.yml),
both using Node 20. Successful verification below the shared deadline still needs
actual measured proof; no timing success is inferred from these limits.

## One delivery verification window

The owner authorized a complete test run of up to45minutes on2026-12-16.
The delivery coordinator starts one deadline below45minutes before publishing
verification inputs. Local hooks, hosted queue/setup/work, collection, independent
audits and cancellation consume that same window. Do not concatenate a full local
run and another full hosted run, reset the clock for each phase, warm caches off
the clock, or accept an unfinished check when the window expires.

After independent Source review, freeze the staged tree, sole parent, exact
message and author/committer identities and dates. An explicitly **unqualified**
`git commit-tree` object may be pushed only to a fresh review ref to start hosted
verification while the ordinary `git commit` runs the unchanged normal hook.
The final porcelain commit must have exactly the tentative object's SHA. Signing,
encoding, hook/index mutation or a moved Main base that prevents that exact match
fails closed. The tentative object and review ref are inputs to qualification,
not accepted commits. Main stays held until both actual normal and exact hosted
results and independent audits pass. Reuse that exact completed review proof on
Main instead of running it again.

If the overall window expires, fail the attempt and request cancellation while
the cleanup reserve remains. GitHub cancellation is asynchronous: an API success
means **requested**, not stopped. Record remote completion as unknown until
observed; do not keep waiting for hours or count a timeout as a successful speedup.

## Local deadline and independent scheduling

`python3 scripts/verify.py` and `--staged` start one 44-minute monotonic budget
before cache admission or snapshot export. The staged child inherits a shorter
work deadline, reserving the supervisor's final two minutes for owned cleanup and
partial evidence. A staged child reserves a further 90 seconds for its parent,
and the wire-client qualifier reserves 60 seconds for its separate-session server.
Each parent gives its child enough TERM grace to finish that shorter budget. A phase uses the smaller of its existing timeout and the
remaining shared budget; queued work cannot renew it. Timeout, output overflow,
interruption, incomplete cleanup or incomplete evidence fails verification.
This is a bounded pass/fail result, not a promise that broken code, an undersized
runner, an unavailable service or an unresponsive kernel will produce a pass.
No cache warming or retry is silently excluded from a run's reported duration.

Compiler products use separate ordinary, headless, renderer and production-audit
lanes below an exclusively locked, canonical, owned `GZ_VERIFY_BUILD_CACHE`
(default `~/.cache/gz-sim-verification`). A competing invocation fails admission
instead of waiting behind another whole suite. Compiler/toolchain, manifest/lock,
configuration, instrumentation wrapper and feature-profile identities partition
the cache. The wrapper path is content-stable. Cached products still go through
Cargo's current graph checks; neither passing results nor coverage counters are
reused. Each invocation creates a new profile run and RAW directories outside the
build cache. Source changes, object identity and full prepared target rosters
remain checked before acceptance.

Independent ordinary checks and coverage run concurrently. The two coverage
profiles have separate Cargo targets and RAW. Each profile compiles its existing
standalone coverage runner before the cold Cargo preparation, so a completed
cold build does not need a new runner-compilation permit behind another
profile's long runtime commands. Runner Source, compiler arguments, output path
and subsequent executable/argv/hash checks stay unchanged.

After full preparation, module-ownership validation runs once before the
independent workload callbacks. CPU pressure, GPU qualification, replay courses
and registered cases are four siblings in the existing bounded batch; pressure
can queue without waiting for GPU qualification to finish. The two retained
pressure cases remain separate owned processes with their original commands,
steps and assertions. GPU and pressure keep distinct channels, receipts and RAW
prefixes. Ordinary test groups still overlap these workloads. FIFO admission and
resource contention can still delay a ready callback; this changes dependency
order, not the workloads or a guarantee of immediate admission.
The maintained process owner derives one aggregate command limit from observed
CPU availability: `min(16, CPUs, max(8, floor(CPUs / 2)))`. This retains limits
4 on four CPUs and 8 on sixteen CPUs, then admits 12 on twenty-four CPUs and at
most 16 on thirty-two or more CPUs. Four workers per batch, five scheduling
levels and owned cleanup/reaping remain unchanged. FIFO orders arriving tickets;
it provides no per-profile quota, reserved share or immediate-admission guarantee.
Queued cancellation or expiry releases its place without renewing the budget.
Compiler, libtest and software-Vulkan thread bounds remain separate and unchanged.
The two retained pressure cases use separate processes
concurrently; each keeps its exact case and `--test-threads=1`. Their original
stdout/stderr channels are retained separately and joined in declared case order.
Both case results, the complete roster and fresh counters remain required.
Cargo, libtest and software-Vulkan thread counts are bounded separately. The
existing runner isolates exact cases in `local_robot_foundations`, `terrain_walk`
and `walking_robot`, preserving their ignored cases, arguments and assertions.
All retained pressure durations, physics steps, numerical tolerances, default
ignore policy, feature graphs and strict coverage thresholds are unchanged.
Successful complete verification below the deadline requires actual measured
proof; a timeout must never be described as a performance success.

Before overlapping runtime qualification and coverage, the default normal,
exported staged child, coverage-only and headless-core paths run bounded
`cargo fetch --locked` with the inherited environment and common deadline. This
establishes pinned workspace inputs before the offline Rapier qualifier can race
a cold coverage fetch. It neither changes the lock nor overrides an inherited
`CARGO_NET_OFFLINE=true`; missing pinned inputs fail closed. Ordinary-only,
renderer-only, renderer-companion and aggregate roles add no such fetch. This
readiness work is inside the verification window, not an off-clock warmup.

The owned camera test wrapper checks the actual child's successful exit, unique
selected test and one canonical successful single-test summary. Under
`--nocapture`, owned diagnostics may separate the selected-test row and its
standalone `ok` completion; the parser joins that unique completion while still
refusing wrong, duplicate, failed or absent test evidence. Namespace/TCP
witnesses, watchdogs and lifecycle checks remain unchanged, as do application,
frame, geometry and wire assertions.

## Bounded coverage test groups

Both profiles retain the same `primary`, `cli` and `scene` logical groups and
full feature-aware cold Cargo preparation. Primary and Scene still execute their
original Cargo commands and reconcile their compiler records with preparation.
CLI uses the same full selectors, features and integration-test anchor in a
genuine Cargo `-- --list` discovery through the maintained coverage runner. That
invocation captures Cargo's actual per-package argv, cwd and environment and
executes the actual harness listing, without running test bodies. Its complete
compiler/executable graph must match the cold selection before runtime begins.
No target, feature, test, ignored course, assertion or strict gate is removed.

Each immutable prepared CLI test binary then runs exactly once through the same
runner with its captured Cargo runtime context. Known heavy EXAMPLE targets use
a static centisecond table of retained sixth/seventh-run component observations.
For the three existing isolated families, the priority score is the larger of
observed maximum case time and the ceiling of observed case-time sum divided by
the admitted case-worker count. Other known examples use observed maximum whole-
harness time; unknown and nonexample roots score zero. Sort by descending score,
then absolute executable path. Thus the same table adapts to the existing local
four-case and four-CPU CI two-case policy without filtering any root. These are
historical scheduling proxies, not runtime history loaded during a gate, a lease,
or a future timing bound. The entire prepared roster still runs once.
At most four CPU-bounded binary workers share the aggregate FIFO limit described
above and the common deadline.
The existing inner case policy remains capped at four on the local owner and
two on four-CPU CI; it is not forced to one. Package cwd, dynamic-library paths,
libtest arguments and the full private Cargo environment are replayed, changing
only the internal capture flag and the runtime LLVM filename. The existing exact
case runner retains its original isolated-course semantics and default ignored
behavior. Neither scheduling level retries failures or renews the time budget.

Private full environments stay in fresh owned 0700 temporary directories outside
all retained artifact trees, with exclusive 0600 context records, bounded size,
identity/hash checks before and after runtime and guarded cleanup. Non-Unicode
contexts and inherited descriptor-backed jobserver flags are refused rather than
silently altered or replayed after Cargo exits. Only an exact positive allowlist
of documented Cargo/package fields, known Cargo binary keys and selected loader
paths is public. Unknown keys and credentials are never published. Context and
environment digests are opaque provenance; independent DATA readers cannot
rehash private bytes that were deliberately not retained.

The typed CLI plan records `execution_kind: prepared-binaries`, the original
logical Cargo intent, the actual discovery command/channels, the retained runner
ELF and one actual execution record per selected binary. Each record binds its
compiler object and before/after hash, runner/argv/cwd, bounded public environment
projection, declared LLVM override, status and original stdout/stderr hashes.
Discovery compiler/list channels are preparation evidence, not runtime results.
Per-binary runtime channels concatenate in deterministic execution order into
`tests-cli.stdout`/`stderr`; the three original group channels remain the source
of actual test counts without counting this diagnostic view again. A shared
64 MiB stdout allowance and separate 64 MiB stderr allowance cover discovery and
all CLI children together, including partial cleanup drains; the limit is not
multiplied per binary or per concatenated view.

Retain the bounded 8 MiB group plan and its evidence hash, cold preparation,
original discovery and per-binary channels, the compiled runner and all original
runtime RAW. Discovery RAW remains in the separate `cli-discovery-raw` sibling
with its own exact manifest; it is never merged into runtime coverage. Each
runtime owns a distinct `cli-exec-NNN-` RAW prefix. A successful invocation
requires positive fresh counters unless its original stdout proves an empty,
unfiltered libtest harness: exactly the `running 0 tests` header and one canonical
successful summary with zero passed, failed, ignored, measured and filtered tests,
with no other nonblank or test rows. Only absence of that invocation's prefix
files is permitted in this case; present but zero-byte files remain a failure.
The original actual-zero exit, unfiltered argv, runner/executable hashes and full
roster remain mandatory. Every nonempty, ignored, filtered or ambiguous harness
still requires positive fresh counters. Whole-profile RAW, complete object graphs
and strict coverage remain mandatory; this is not a general LLVM-warning waiver.
Preserve partial original channels on failure. Local and official DATA readers independently validate the
typed CLI roster, exact public-key allowlist, immutable compiler/runner identity,
every actual status/channel and combined reconstruction; Primary and Scene keep
their existing Cargo checks. Missing, foreign, duplicate, changed or failed
records prevent acceptance. Staged and hosted custody must retain this complete
closure. A passing binary or component never substitutes for a full profile,
fresh runtime RAW merge, strict coverage, hooks or hosted qualification.

Every command retains bounded output, owned cleanup/reaping and the smaller of
its maintained timeout and remaining shared budget. Timeout, overflow, nonzero
status or incomplete evidence remains failure. Resource and fault guards remain.
This Source scheduling change is not an executed pass or measured speedup.

## Bounded wire-test observation

In `apply_link_wrench.rs`, the canonical-command wait updates the server and,
only while its original predicate remains false, sleeps for at most one
millisecond capped by the remaining absolute five-second deadline. This paces
paused clock publication so callbacks have an opportunity to run. The command
is sent once; its counters, payload, physics, reset and shutdown assertions are
unchanged. This does not establish the cause of the earlier hosted failure.

In `imu_reference_frames.rs`, withdrawal uses the maintained fixture-owned
matching receipt: observe a positive callback, then a newer negative callback
consistent with the same handle's routing snapshot, within five seconds and the
64-callback bound. This is not a fence for the production listener. The original
16-by-10-step search for a complete due interval without acquisition, followed
by the 20-step held-sample/counter window, remains the demand-absence oracle.
The receipt regression rejects absent, stale, mismatched, expired,
renewed-positive and overflow observations; packet, reconnect, reset and removal
assertions remain unchanged. Original failed runs stay failed. Complete the
whole correction/regression/documentation batch and independent Source review
before one consolidated required verification cycle; no test or command retries
convert a failure into a pass.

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

## Pinned inputs and complete test ledger

Pin the retained Rust compiler, dependency/source inputs, assets, environment,
GPU/driver where applicable and build flags. Preserve original upstream fixture
identities in frozen originals/Git history, captured golden data, historical test
inventories and recorded reference outcomes. Do not keep owned C++ generator or
peer source merely to rehash it: bind its recorded historical identity and retain
the existing data/pin assertions without compiling or recapturing anything. The old P0
C++ build/CTest/gtest execution plan is historical and no longer a release
prerequisite. Ruby and the retired DART/MuJoCo product backends are not active
requirements either. Do not delete their historical inventories.

Enumerate actual retained Rust, Python, CLI, integration, regression, backend,
GPU, wire, performance and behavior-bearing example cases. Track disabled cases
and conditions; compare the applicable runtime roster with the reviewed source
inventory. Mark cancelled C++-specific cases as retired, separately from retained
behavior implemented or faithfully ported into Rust.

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
expansion. Reviewed ledger acceptance requires no unmapped retained cases,
unexplained fixture/count changes, duplicate IDs or missing evidence for a pass.
Maintained automation enforces its implemented selected inventories and gates;
it does not establish complete upstream enumeration or universal ledger coverage.
Review must reconcile the remaining ledger scope explicitly. Early milestones
can carry clearly pending future tasks; P7 cannot have retained-scope pending,
unavailable or failing required cases.

Do not mark baseline failures as Rust passes. Investigate them, record any
upstream defect separately, and add corrected behavior only with a reviewed
specification. A new tolerance or corrected fixture needs an explanation and
regression test, not a blanket waiver. A flaky test needs repair or a documented
blocking issue; automatic retries do not convert it into reliable acceptance.

### Historical C++ Zenoh runtime probe after the recorded libc update

This section preserves the old procedure and evidence interpretation. Its C++
probe/SDK execution and native-client provenance requirements are cancelled by
the wire-only decision; none is an active release prerequisite. The original
records and failed outcomes remain immutable. The following historical wording
does not authorize a new probe or require native execution.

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

DART was cancelled under the existing backend decision; C++ qualification is now
also cancelled. This retained procedure is historical only and authorizes no
execution. Its literal gates and records below describe the earlier checkpoint.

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

1. **Retained harness:** exercise the retained Rust/Python/CLI or language-neutral
   wire surface with the applicable original assertions and fixture semantics.
   Retire C++ API/ABI/SDK/native-process harness obligations explicitly; an old
   C++ client is not a required compatibility implementation.
2. **Faithful port:** retain input/fixture and assertion semantics, including
   exception/error and lifecycle checks. Rust ownership differences can change
   expression syntax; they cannot remove behavioral cases. Review both sources.
3. **Behavior/wire comparison:** use the same retained inputs and independently
   meaningful expected observations. Compare physical values, protobuf payloads,
   canonical keys, protocol responses, timestamps, specified ordering and resource
   outcomes. Canonicalization must not erase meaningful differences. Historical
   references may explain the oracle without requiring a new C++ process.
4. **Explicit removed scope:** classify Bullet/Bullet Featherstone, GUI-only,
   Ogre-internal, CMake-only, and all cancelled C++ interoperability/API/ABI/SDK
   or superseded implementation-mechanism tests
   with rationale. Preserve their relevant user behavior through another route.

The release report publishes counts for all four routes and unresolved cases.
It must not say every upstream test ran unchanged unless that is literally true.

## Numerical and sensor validation

DART and MuJoCo execution is retired. Retained Rapier f64 and TPE tests preserve
their physical contracts, original fixtures and predeclared error budgets, not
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

Use pinned cargo-llvm-cov and matching LLVM tools to generate JSON with line and
region counts. Stable Rust coverage is the primary gate. Branch coverage is
currently an optional/unstable toolchain feature in cargo-llvm-cov; keep a pinned
additional diagnostic job rather than pretending it is an equally stable gate.
[cargo-llvm-cov documentation](https://github.com/taiki-e/cargo-llvm-cov)

Compare integer counts, not rounded percentages:

```text
count > 0 AND covered * 100 > count * 95
```

Apply that independently to lines and regions for each production crate and the
whole workspace. Add a changed-production-lines >95% gate to stop an already
large crate hiding new untested code. No crate can borrow another crate's coverage.
Every real file must appear in the report; missing instrumentation is a failure,
not zero executable lines or an implicit exclusion.

Use a checked-in coverage manifest listing production roots, crates, supported
feature profiles, required runners, and explicit exclusions. Allowed candidates
for exclusion: generated protobuf/bindgen output and unmodified third-party code.
Record provenance and generation hashes. Test code/bench harnesses are outside
production metrics. Include handwritten build logic, macro implementations,
adapters, error paths, and native-boundary Rust code when executable and owned.
Do not exclude entire FFI, IO, rendering, or “hard to test” modules.

Additional executable developer tooling gets its own tests and coverage policy;
it must not inflate product coverage. Cancelled C++ interoperability bridges and
clients are retired rather than counted as covered. Unmodified dependency
internals and historical retired backend records do not belong in the rewrite
denominator. Retained executable Rust IO/wire boundaries remain covered.
GPU shaders cannot be measured by Rust LLVM coverage; list every shader entry
point and required analytic/image tests separately. Be explicit about this limit.

Required coverage profiles include core/no renderer, every retained physics
adapter, rendered sensors, demand-driven system lifecycle, and logging/transport bindings.
Keep independently useful supported configurations (e.g. headless TPE and Rapier)
tested rather than compiling only one all-features binary. Features may be mutually
exclusive; `--all-features` is not a universal verification strategy.

Merge raw profiles only for compatible instrumented builds and matching source
revisions. Different OS/toolchain/feature builds may need separate reports.
Calculate a source-level union carefully when valid, but also require each
supported configuration's behavior tests and declared coverage gates. Never average
percentages across reports. A missing backend/GPU profile blocks qualification.

The experimental RENDER-01 verifier declares separate headless and renderer
profiles in `planning/coverage-profiles.json`. It keeps their raw profiles and
reports separate, includes the full simulator core and scene crates in the renderer
feature union along with `gz-render-scene`, and
requires the actual worker binary and worker-produced raw data. The explicitly
identified test-support package contains only helper fixtures and is not a
production package; it is still built and tested in the renderer profile. No
production source is exempted. A narrowly scoped syn-based check may identify the
renderer crate's declaration-only facade as having no executable code, but only
when the actual GPU module is independently instrumented and passes both coverage
thresholds. An inactive GPU module, unproven facade, missing raw profile, or missing
retained evidence fails the gate.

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
historical `pthread_join_proc.cc` implementation diagnostic is removed from this
candidate with dedicated C++ source. Its frozen original and observations remain
historical: the observation was scheduling-dependent, and an unobserved race
never established a pass or justified restoring the proc assertion. Retained
Rust lifecycle controls and the independent C `exit_stall.c` fault control remain.

The CI renderer run selects Mesa llvmpipe and asserts its CPU adapter identity.
That is software Vulkan evidence only. It does not qualify a physical GPU, and
RENDER-01 remains unaccepted while its simulator integration, independent review,
and complete staged/hosted checks remain incomplete. The earlier local renderer profile predates the scene producer; the expanded
profile must pass independently and does not replace those checks.

## Pre-commit and CI

The wire-only retirement must remove owned C++ source and dedicated compiler,
SDK, provisioning, capture and native-process infrastructure from the candidate,
including unsupported entry-point tombstones, while preserving the
remaining Rust/wire/physics/GPU/coverage gates. A successful old C++ run is not
required after retirement, and removing that scope does not mark it completed.
Historical native-off proof below retains its original counters and description;
it must not reintroduce a retired C++ prerequisite into the current matrix.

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

The intended interface below is a P1 design, not an existing command. Historical
DART/MuJoCo commands are omitted because those backends are cancelled:

```text
cargo xtask verify --staged
cargo xtask verify --profile headless-tpe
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
| Wire/GPU | Real retained wire/physics/GPU controls or exact-tree evidence from designated runner | Mandatory supported profile and GPU jobs; no C++ SDK/process gate; unavailable retained work is not success |

`--staged` must verify the staged snapshot in an isolated directory/index export,
not unstaged local edits. Reuse cached results only if keyed to the full source
tree, lockfiles, toolchain, features, native libraries, test data, and runner
identity. If required supported GPU/physics/wire coverage cannot run locally, the hook may submit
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

Workspace executable policy metadata uses `cargo metadata --locked --offline --no-deps`.
Its exact nonempty workspace member IDs must equal the returned package domain.
Every measured executable still joins by Cargo package ID and retains its named
optimization, debug-assertion and overflow-check policy. This query does not
resolve unrelated target-platform dependencies or use the network.

CI execution ownership balances each complete cohort roster across four shards
using deterministic measured-cost estimates. Unit identities and numerical
workloads are unchanged. Longest estimated units are assigned first, with stable
unit-ID ties and least-loaded/numeric-shard owner selection; shard zero reserves
100 seconds per group for auxiliary work. See [R17's cost contract](R17_VERIFICATION_BALANCING.md).
Every shard carries the complete Source/Cargo/context roster, and each assigned
unit executes once with fresh RAW. Final aggregation independently reconstructs
assignment and rejects missing, extra, duplicate, wrong-owner or inconsistent
inputs. Auxiliary courses and eligible cache saves remain owned by shard zero;
followers retain their actual runtime objects for physical identity checks.
Local staged verification remains complete and unsharded.

The following observations describe earlier scheduling attempts, not the current
four-shard policy or a successful whole-cycle timing claim.

Attempt27 completed headless producer0 in20m00s and producer1 in23m10s. Both
renderer shard1 rosters completed all279 primary and44 scene units, but26 core
and108 companion CLI units remained unfinished at timeout. The CLI-only split
moves100 of353 units in each renderer cohort from shard1 to shard0, leaving179
and174 respectively. These observations justify redistribution, not a successful
speed claim. Every test, fresh RAW counter, compiler object and strict coverage
requirement remains mandatory; complete timing still needs the final cycle.

Attempt28 reduced headless shard1's verifier interval to18m05.5s, but renderer
shard1 still ended with one unfinished CLI case and companion shard1 with three.
Both had completed all279 primary and44 scene units; their full builds took
1m40s and1m36s. The remaining cases were the receiver early/late drop comparison
and two sheet overhang/reset comparisons near the end of the foundations queue.
The existing case-order hook now starts those three cases immediately after the
retained fine-material priority case, so they can overlap the remaining work.
This changes launch order only: stable unit identities, shard owners, CPU slots,
exact commands, ignored policy, numerical workloads and fresh coverage remain
unchanged. Core renderer shard0 completed its execution roster but its carry
convergence and payload-shelf cases finished last, taking199.28s and145.25s.
Those two serial-transfer cases also start first in their existing family queue.
The later cancellation still prevents a complete timing result; moving these
measured tails earlier is not a successful whole-cycle speed claim.

Attempt29 passed the complete local normal in758.819s and the independent local
audit in47.302s, but hosted headless1 and companion1 exhausted their execution
budget. All nine jobs are terminal; the failed whole attempt took1682.636242s
including evidence retention. Headless1 built in4.48s and had one late receiver
margin case left. Companion1 built in2m06s and still had a primary/CLI backlog.
Measured core-renderer timings support moving primary bucket3 and the four
named cases to shard0: estimated loads become about4025.5s on0, including measured
auxiliary work, versus3524.0s on1. These are sums of individual test wall times,
not CPU measurements or a makespan guarantee. The margin and terrain-walk feedback
cases also start earlier through the existing order hook. The retained feedback
unit belongs to the canonical `terrain_walk.rs` example and previously ran on
shard1, taking382.06s in the core cohort and607.34s in the companion cohort.
That two-shard batch also failed hosted verification in attempt30: the complete
local normal passed in777.843s, but core-renderer0 and companion0 timed out and
headless1 exposed an actual publisher-readiness race. The failed whole cycle
closed in1690.114048s. The current four-shard batch is unverified; every assertion,
process boundary, fresh RAW counter and strict coverage gate remains required.
M49/M52 now wait on the real publisher's matching state while paused, preserving
all simulation counters before their unchanged fixed acquisition courses.

Producer artifact uploads use lossless compression level1, matching final
artifacts. This compresses sparse RAW counters and transcripts before transfer;
original file bytes, hashes and complete input membership remain unchanged.

After the verifier has reaped its owned processes, staged retention treats the
completed export as immutable. On the same filesystem, it retains each profile
file by a fresh hard link with descriptor and SHA checks. Removing the temporary
export leaves the retained evidence name and bytes intact. Cross-filesystem
retention falls back to a streamed copy only for `EXDEV`; that fallback still
requires space for both copies. Other link failures fail verification.

## Immutable Ubuntu indexes

The original final run and its hosted-only recovery both encountered Ubuntu
`Packages.xz` size/hash mismatches before tests. The temporary official Ubuntu
source now sets per-stanza `By-Hash: force`, requesting hash-addressed indexes
even when the source does not advertise support. APT may still try the stable
filename after a missing hash object; every accepted index must match the
Release hash, so a mismatched fallback remains a failure. The exact reason the
affected runners originally used stable filenames is not retained. APT normally
enables by-hash only when supported, and source/index settings can override that
default.
Signed-By, suites, components, package upgrades, four-minute provisioning caps and
the original shared deadline remain unchanged. No insecure fallback or retry is
added. The private loopback regression exercises the actual APT fetch boundary
with a conflicting stable index, missing/tampered hash objects and a successful
byte-correct stable fallback. It requires an actual integrity error for bad bytes.
Its test-only trusted repository does not establish production signatures or
hosted success. The original 595-test run failed only because its missing-object
control incorrectly prohibited APT's observed stable-name request; that failure
remains retained.

## Bounded signed-metadata refresh

The later 0208 hosted run again encountered the same Ubuntu index size mismatch
with By-Hash force enabled. The exact server/proxy cause remains unknown.
Provisioning now permits at most two complete updates, each in a new owned list
directory. Only exit 100 with an actual hash/size error and no signature error
qualifies for the second update; it reacquires Release metadata and indexes
together. A blank failed-fetch companion line is allowed only alongside that
actual integrity error, matching the retained log. Other nonempty unknown errors
and signature failures stop immediately. `No-Cache` and zero `Max-Age` request
fresh HTTP/HTTPS responses; they are mitigation, not proof of a proxy defect.
Installation uses only the complete successful attempt's indexes. Source signing,
hashes, `--error-on=any`, selected packages and upgrades remain mandatory. The
existing four-minute step is tightened to 225 seconds including owned captures
and cleanup, with 75 seconds maximum per update and the same inherited deadline
minus 120 seconds reserve; no retry renews it. Captures remain bounded at 1 MiB per
channel. Cleanup first requires reaped owners and absent owned process groups,
then uses a bounded privileged removal of only the authenticated fresh list/cache
directory, including root-owned install entries. Capture files are removed last.
A failed identity, retirement or cleanup check fails and retains remaining proof.
The shell regressions cover bounded retry/refusal, successful-state installation
and budget exhaustion. A loopback actual-APT control changes the Release/index
set after an integrity failure and proves fresh metadata acquisition before one
recorded install; its trusted unsigned repository is test-only and establishes
neither production signatures nor hosted success. Frozen failures are preserved.

## Actual publisher readiness for fixed sensor courses

The fdb2 hosted lidar course failed when its exact 40ms cutoff had no reading.
The underlying callback interleaving remains unknown. Source demonstrated that
`Peer::ready` observes temporary probe publishers, while subscriber-gated lidar,
air-speed and logical-camera acquisition reads the actual owned publishers.
These three fixed-cutoff fixtures now wait read-only for the latter state while
paused, before initial, rewatch and reset courses. The existing 5-second wall
bound, 40ms window, steps, canonical payloads, geometry, noise, seed/reset and
retirement oracles are unchanged. Withdrawals also fence actual demand.

The public read-only `has_lidar_subscriber` and `has_air_speed_subscriber` queries
report the live sensor's publisher match; `logical_camera_subscriber_matches`
reports the actual `(image, frustum)` pair, whose union drives acquisition. A
match does not prove delivery, and Always/viewer policy is not a network match.
Unknown/retired identities and closed worlds remain errors. New real-route
controls cover absent demand, per-ID/route transitions, withdrawal and lifecycle,
while snapshots prove unchanged elapsed time, epoch, pending steps, samples and
counters. Logical-camera image-only/frustum-only acquisition remains covered by
the original exact courses. Pose, odometry and joint-state publishers are
unconditional and are outside this demonstrated demand-gate correction.

This changes shipped server-library Source. Prior package/application binaries
cannot be relabeled as the new product: fresh package, installed application,
wire, browser/control/shutdown and required normal/coverage/hosted/DATA gates
remain required. No pass is claimed until the completed reviewed batch runs.

## Bounded package-index provisioning

The 07108c hosted headless producer timed out in its first 75-second APT update,
before tests; temporary cleanup previously discarded the captured fetch output.
The exact network cause is unknown. Each preserved Ubuntu source stanza now
selects `Targets: Packages`, and update disables translations. This avoids
unneeded translations, command suggestions and application metadata while
retaining the original suites, components, architecture, Signed-By, package
requirements and compiler/native ABI fingerprint.

HTTP and HTTPS use a 20-second connection/data-inactivity timeout and one retry
per file for update and install. These remain inside the unchanged 75-second
update cap, 225-second provisioning budget, four-minute step and original shared
deadline/reserve. The existing second whole metadata update is still allowed
only after a proven hash/size error, never after a timeout or signature failure.
Signing, Release hashes, By-Hash policy and `--error-on=any` are unchanged.

After owned children are reaped, a failed update/install retains its actual
bounded stdout/stderr as exclusive 0600 files under
`artifacts/verification/ubuntu-provisioning` and prints them before guarded
private-state cleanup. Unknown/live owners still prevent cleanup. Regressions
cover the actual timed-out child and retained channels, exact all-four shell
options, malformed target fields, and loopback APT package-only selection with a
transient disconnected index fetch and full metadata refresh. The loopback
repository remains explicitly unsigned/test-only; no hosted speedup or outage
immunity is claimed. Existing passed product/package/application evidence keeps
its original Source identity; affected provisioning regressions and hosted gates
still require actual qualification.

### Runner-local Ubuntu mirror selection

Hosted runs 50071993349 and 50081279667 exhausted their first 75-second
update while downloading signed Noble indexes from the fixed archive. Before
provisioning, every producer measures a 1 MiB HTTPS range on the large Noble
universe index concurrently at three Ubuntu archive endpoints. Each request
has a five-second cap. Only a complete 206 response counts. The runner selects
the quickest completed transfer and logs each observation. Canonical archive
ordering breaks ties and provides the default when no probe completes.

The probe supplies a hostname for APT. It cannot supply package bytes, keys
or indexes. Explicit security-only sources keep their original endpoint.
All suites, components, requested packages, signed metadata, Release hashes
and install checks remain in force. APT gets up to 105 seconds for an index
update, in the original 225-second provisioning budget. It then fetches the
requested packages and their selected dependencies and upgrades with
`--download-only`. The first fetch on a fast index update is capped at 55
seconds when a second archive is available. Each attempt has its own package
lists, cache and archive directory. The download runs as the runner user and
reads the real package database without taking system installation locks.

If the update or download times out, the runner can restart on the second
archive after the first process group has retired. It requires sufficient
time and clean diagnostics. The new attempt authenticates its own signed
indexes and downloads all required packages. An index integrity failure
still has the existing narrowly checked retry. All paths share a maximum of
two attempts. APT then installs once with `--no-download` against the
successful attempt’s lists and archives, under normal system and dpkg locks.
An interrupted installation fails
the job. The runner retains bounded update, download and installation
diagnostics on failure.

Local `--staged` reuse is an explicit paired input:
`GZ_VERIFY_STAGED_REUSE_PROOF` selects the Root-authenticated original manifest,
and `GZ_VERIFY_STAGED_REUSE_SHA256` pins its bytes. Admission requires the exact
candidate tree/direct parent and all Git blobs/executable modes unchanged except
`.github/workflows/ci.yml`, `tests/test_ci_ubuntu_sources.py`,
`tests/test_verification_workflow.py`, `docs/TESTING.md`,
`scripts/verify.py`, `tests/test_staged_reuse.py`, `docs/DELIVERY_PLAN.md`,
`docs/HANDOFF.md` and `planning/delivery-phases.json`. Verifier AST admission
also limits its executable change to the named reuse path; invalid or incomplete
proof fails closed. Without this explicit pair, the full normal hook is unchanged.

The hook exports exact current index bytes and runs the affected APT, workflow
and reuse regression modules plus Python AST syntax checks under the original
deadline. `artifacts/staged/.../staged-reuse.json` distinguishes these fresh
commands from the original 07108c normal, Rust/strict coverage, package, installed
application and independent DATA identities. Original Python totals are not
reported as execution of the changed candidate. Reused evidence keeps its original attribution; all 15 hosted roles remain
mandatory and fresh. Independent
post-hook readers can repeat `validate_staged_reuse(proofpath, sha256, tree,
parent=...)`; a reuse receipt alone does not grant acceptance.


## Native artifact-transfer bounds

Run 49905859193 passed all 13 verification steps but failed qualification when a
3,506,438,144-byte companion upload and the core shard-batch download each hit
their native 120-second caps. All six coverage uploads and both native parallel
shard-batch downloads now allow at most five minutes, only after an immediate
`remaining_budget(os.environ, reserve=420)` admission confirms a positive real
inherited deadline. Uploads retain `always()` diagnostics but additionally require
the admission step's successful outcome; failed admission prevents the action.
The ordinary small input download keeps its existing two-minute/240-second
policy. Compression level1, every RAW/path, strict final coverage, original
44-minute work/45-minute whole deadline and artifact identity checks are intact.
The workflow regression executes each actual admission with the real maintained
helper under a deterministic clock: fresh admission succeeds, exact reserve,
expired, missing and nonfinite deadlines fail before filesystem mutation. It
also checks immediate step ordering and explicit upload outcome gating. No
transfer speedup, hosted pass or Main compatibility is claimed before final
integration and qualification.


## Recovering a failed artifact transfer

A failed upload or download is a failed run, even if its test processes passed.
Do not rerun the full producer suites to repair a finalizer-only transfer failure.
The maintained workflow accepts paired `recovery_run` and `recovery_attempt`
inputs on an explicit same-repository review `workflow_dispatch`. Both finalizers
must authenticate the original thirteen successful producers, exact original
artifact IDs/digests and index outputs, and the reviewed Source-equivalence map.
A missing half of the pair, changed product/build/coverage inputs, unsuccessful
producer, changed original index, or expired artifact fails closed.

Producer results retain their original run, attempt and Source identities. The
new final coverage index records the current finalizer and the original producer
provenance separately. The finalizers perform full original RAW aggregation and
strict coverage checks; this is reuse of completed test executions, not reuse of
an uncomputed coverage pass. The failed original whole run remains failed.

The normal staged hook reuses only its explicitly authenticated original product
checks and runs the changed provisioning/workflow/reuse/helper/shard regression
suites freshly. Package and application reuse must preserve the original package
commit and its complete nonproduct Source-equivalence chain. Independent DATA
reads retain the same distinction. A recovery verification window includes its
own setup, queueing, downloads, finalizers, audits and cleanup below45minutes;
report previous failed attempts separately, never hide them in a speed claim.

The immutable ELF bundle can exceed3.5GB. Native parallel shard downloads have a
ten-minute cap and require more than720seconds on the original shared deadline
before starting, leaving the unchanged120-second retention reserve. No nested
step renews that deadline. All ordinary pushes/PRs still execute the complete
fifteen-job DAG. When publishing a prepared recovery-only candidate, suppressing
the redundant automatic push workflow with `[skip ci]` requires the explicit
exact-commit recovery dispatch and all its actual gates before Main publication;
it never substitutes for the normal staged hook or hosted acceptance.


## Refreshing one missing executed object

The selected runtime-object correction refreshes only core renderer shard3.
The other twelve successful original producers retain their original run,
Source, index and artifact identities; the superseded original shard3 remains
historical evidence. Both current finalizers must authenticate this exact mixed
roster, without combining companion and core execution contexts.

Full Cargo target/profile/feature metadata and the complete execution-unit union
remain strict. Each actual execution's before/after binary SHA and size must
match its elected retained ELF body. The object supplier may be shard0 even
when another shard executed that identical binary; a differing executed body
requires its own authenticated transport. Unused independently compiled copies
are not substituted for executed bytes. All original RAW, Source and artifact
provenance remains retained, and the final native coverage checks and thresholds
are unchanged. A missing body, conflicting execution SHA, incomplete unit union
or failed current shard is a failure, never a partial coverage pass.

The affected staged hook runs seven fresh command groups, including the
prepared-CLI regressions. Its receipt records the reviewed shard-provenance
correction explicitly rather than claiming the entire verifier AST is unchanged.
Unchanged product checks keep their original identities and are not rerun merely
to refresh reporting.
