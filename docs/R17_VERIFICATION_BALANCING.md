# R17: verification workload balancing

R16 is accepted at Main `618137ee58c2e8ed1bf24fae7bb1932ced26acb0`.
Its core renderer producers took 34m15s, 27m16s, 16m03s and 18m23s.
The slowest producer determines when aggregation can start. R17 replaces hash
bucket assignment with deterministic cost-aware assignment of each complete
Source-derived execution roster across the existing four shards.

## Scope

Keep execution-unit identities, exact case/module boundaries, Cargo discovery,
all test commands and assertions, ignored-case accounting, resource limits,
coverage thresholds and actual binary/RAW provenance unchanged. Keep pressure,
other auxiliary qualifications and canonical finalization on shard zero. Account
for that auxiliary load in scheduling ordinary units. No runtime timing database,
new worker service, transport layer, product behavior or release tag is added.

The cost table retains 26 units observed at or above 120 seconds in accepted
R16 run 50814267426, attempt 1. It takes the maximum of each exact unit’s
headless and core-renderer libtest elapsed time, in centiseconds. Existing
canonical whole-root estimates supply other known costs; unknown units use one
second. A 100-second allowance per group reserves modest shard-zero capacity
for auxiliary work. These are scheduling estimates, not measured CPU time or summed wall time.

Scheduling costs are immutable source hints derived from retained measured work;
they are neither deadlines nor proof of a future runtime. Unknown units retain a
positive fallback cost and always execute. Reconstruct the complete roster before
assigning owners, use stable unit-ID tie breaks, and independently recompute owners
in the official audit. Local unsharded execution remains unchanged.

## Acceptance and comparison

Finish implementation, regression source, documentation and independent review
before one consolidated verification cycle. Preserve the normal staged hook,
strict coverage, hosted qualification and independent local/official audits.
Reuse eligible unchanged evidence and compatible compiler products. Missing,
duplicate or misassigned units must fail; a balanced partial roster is not valid.

Compare the slowest producer, complete hosted job span, normal local check time,
collection and audit times separately against R16. Do not sum overlapping tests
or claim scheduling fixes compiler, network or artifact-upload costs. Report
inclusive phase elapsed time and any failures honestly. The under-45-minute goal
is a performance target, with finite operation guards retained.

Fuel, the persistent live demo, pending/frozen trees, compiler products and
original verification evidence remain protected. Installed-package/browser
qualification is unchanged by this orchestration-only scope; no new product or
viewer claim is made. R16's exact qualification is historical, not a pass for R17.
