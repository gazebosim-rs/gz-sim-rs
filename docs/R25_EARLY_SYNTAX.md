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
