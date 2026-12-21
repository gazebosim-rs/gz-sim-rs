# R19: sustainable renderer compiler-cache footprint

R18 is accepted at Main `475bd9826d0085251bc5a6278a4c64908e878197`.
All fifteen Main jobs explicitly reused its exact reviewed qualification in
38 seconds. The successful review cycle took 35m42s; total recorded delivery
was 122.3 minutes plus initial inspection, including a failed cold run.

## Bounded change

The core renderer and independent companion prepare the same canonical renderer
Cargo graph, instrumentation and compiler namespace. Keep their distinct guardian
roles, fresh execution, RAW counters, artifacts and coverage aggregation. Share
only compiler products: both restore the canonical `verify-core-renderer` cache
namespace, and only core-renderer shard zero may admit and save that cache.
Keep compatible legacy renderer restore fallbacks for existing compiler products.
Keep OS/architecture, pinned compiler, native/image fingerprint, source-input
fingerprints, Cargo validation and authenticated source timestamps. Ordinary and
headless caches stay distinct. Preserve all save admission, path, exclusion,
output, resource and finite operation guards; no test result is a build cache.

The retained R18 inventory showed three simulator compiler caches totaling
9.57 GB, including two roughly 3.26 GB renderer archives. Old R17 entries were
absent despite matching compatible fingerprints; the cause of their removal is
unproven. One writer avoids a second renderer archive for future cache generations.
Do not promise immediate repository-size reduction or delete prior entries,
compiler outputs, original evidence, pending/frozen worktrees, Fuel or the demo.

## Acceptance and milestone

Finish implementation, meaningful workflow/cache-compatibility regression source,
documentation and independent Source review before one consolidated required
verification cycle. Preserve normal hooks, strict coverage, complete hosted CI,
independent local and official audits, and actual exact-review reuse on Main.
Observe the canonical restore keys and the absence of companion cache writes in
completed hosted jobs. Record cache hits/misses, stored archive sizes, stage times,
failed attempts and inclusive elapsed time. Reuse unchanged evidence only where
the maintained gates permit it. Forty-five minutes remains a performance goal,
not permission to extend an active finite watchdog or omit a gate.

The release milestone is the checked R19 change accepted and published on Main.
This CI-only change creates no new version, package, product or browser claim.
The existing release and persistent interactive demo remain intact.
