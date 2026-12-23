# R25: reject malformed owned Python before expensive verification

R24 is accepted at Main `3870c87848175a87d776c79b403650a0ae282647`.
The owner authorized the next bounded release and inclusion of R25.

Compile the owned `scripts/**/*.py` and `tests/**/*.py` source bytes at the
beginning of the existing final verification cycle, before Cargo, runtime
qualification, tests and coverage. Compilation checks syntax without importing
or executing inspected files and without writing bytecode. Preserve Python
encoding declarations. Bound traversal, file sizes, aggregate bytes and time;
reject unsafe paths, nonregular entries and exhausted budgets explicitly.

The staged parent first exports and authenticates the index. Its child checks
that exact exported source, including in a tree without Git metadata. Unstaged
working-tree content cannot replace staged bytes. Authenticated staged reuse
checks the exported source before its six existing fresh regression suites.
That replaces the old late syntax subprocess with direct admission; the six
suite commands and their evidence remain required. Historical reuse permissions
are not expanded to admit R25's behavior change.

This admission occurs once inside a final cycle after implementation, regression
code, documentation and independent source review. It is not a per-edit test,
a substitute for tests or coverage, or a new verification framework. Existing
cache setup can precede admission; no claim is made that all setup is avoided.
Retain normal hooks, strict coverage, exact hosted qualification, independent
local/official audits and normal publication. Reuse only eligible unchanged
evidence. Keep finite operation and cleanup limits; 45 minutes is a performance
goal rather than an aggregate stop deadline.

Regression coverage must demonstrate malformed owned source refuses before
expensive work, valid source cannot execute side effects or create pyc files,
nested files and encoding declarations work, staged and working bytes remain
distinct, exported children work, and unsafe/oversized/expired input fails closed.
The original R24 failed run remains failed and preserved. Report measured normal
and hosted durations and inclusive delivery time; early syntax admission does
not promise faster successful Rust tests.

The release also includes the walking improvement's reviewed source and
regressions. Qualify the combined candidate before publication and preserve
active frozen jobs. Retain prior package and replay evidence with its original
attribution. The selected additive release is `v2.1.0`, integrating walking candidate
`a4402622fd543163cec165bff3e12df30ea2bb46`. D38 specifies a semver Git tag
and changelog; no new binary distribution is selected. Keep historical walking
replay evidence and its source attribution; do not claim fresh package/browser
validation or all 322 historical courses from incomplete retained receipts.
Version-only compiler-cache projection is pinned to exact prior 2.0.0 manifests
and lock bytes; Cargo still fingerprints actual 2.1.0 inputs. No dependency
update, result reuse, or broader storage equivalence is admitted. Preserve Fuel,
the live demo, pending/frozen trees, compiler products and original evidence.

## Release-blocking CI correction

The first combined hosted run, `51068862516/1` at `092b9074`, failed after
cold headless and companion renderer shard-zero jobs exhausted their finite
budgets. Eleven producers passed; the two aggregate jobs failed downstream.
The original failure and the passing local/downstream evidence retain their
exact source attribution. No failed result becomes a qualification pass.

Repository-wide cache eviction also removed newly saved build caches while
other branches wrote per-commit downstream caches. Correct the downstream cache
identity and writer policy in the existing workflow; cached compiler products
remain optional acceleration, never qualification evidence. Do not delete other
branches' caches or change billing to complete this correction. The free cache
quota is shared: reducing redundant writes cannot guarantee a cache hit.

New current simulator jobs receive a finite 60-minute fault watchdog, with the
existing inherited deadlines, cleanup reserves and resource guards. This gives
cold compilation additional time; it is not a measured speedup or a new delivery-time
promise. Forty-five minutes remains the performance goal. The integrated accepted
Main policy uses sixty-minute limits for current aggregate and recovery eligibility
as well. Original failed records and their original deadlines remain unchanged;
this does not retrospectively qualify or extend them. Every current job,
test, strict coverage gate and independent audit remains required. Complete the
correction, regression source and independent review before consolidated checks.

Downstream cache keys now identify runner OS/architecture, the matrix toolchain,
the installed compiler's `rustc -vV` digest, and the workspace lockfile and Cargo
manifest hashes. They exclude commit, branch and run identities. Restore fallback
keeps the same platform/toolchain/compiler prefix; Cargo still checks actual
current inputs and rebuilds changed products. No test or proof is restored from
these caches. The four downstream jobs still install their requested compiler,
remove protoc, copy the consumer outside the checkout, and run the consumer with
fresh unlocked dependency resolution as required by the existing downstream test.

All branches may restore. Only a successful default-branch push with no exact
cache hit may save; feature, review, Fuel and pull-request runs cannot create new
downstream cache archives. This uses GitHub's existing [default-branch cache
visibility](https://docs.github.com/en/actions/reference/workflows-and-actions/dependency-caching#restrictions-for-accessing-a-cache).
Restore and save retain pinned actions and finite five-minute limits. The new
namespace does not fall back to the old per-commit keys. No remote cache is
deleted, and no reservation, quota increase or guaranteed speedup is claimed.

Simulator cache restoration has a finite ten-minute step limit inside the same
inherited sixty-minute job budget. The one-minute per-segment download guard,
cache identity checks and failure behavior remain unchanged. This accommodates
large valid caches that were still downloading when the previous five-minute
step limit expired; it does not extend an active run or restart the job budget.
Downstream cache restore/save limits remain five minutes.
