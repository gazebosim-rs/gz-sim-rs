# R21: measure authenticated CI finalization stages

R20 is accepted at Main `cb1291eba6e57b4ff2752132cb298e639ba3c5ae`.
Its hosted cycle took 30m51s and full delivery took 76 minutes plus initial
inspection. Core finalization took 12m31s, including 7m22s in verification;
R19 verification took five minutes. These totals do not isolate decode time.

Independent inspection corrected the initial R21 proposal: all selected R19/R20
objects deduplicated to shard 0, so each profile decoded only one archive.
Parallelizing shard archives would not improve those observed runs. No such
implementation or test changes were made. Do not decode redundant followers or
claim a concurrency benefit. The original proposal remains historical evidence.

## Bounded change

Add compact fixed-label monotonic timing records to existing verifier logs at
archive authentication, decompression, validated extraction, selected object
mapping/validation, RAW merge, coverage exports and audit boundaries. Record
selected archive count so the measurements describe actual work. Keep timing
observational: original results, exceptions, authentication, storage admission,
resource/deadline limits, profile ordering and identity-checked cleanup remain.
Do not log arbitrary exception text, secrets or paths. No new reporting framework,
artifact format, concurrency, scheduler, recovery mechanism or acceptance gate.

Use the actual final required run to separate decode, export and audit costs.
Retained R20 totals are a baseline, not a controlled benchmark. Report measured
stage and full-cycle durations without promising a speedup from instrumentation.
Select the next optimization using the observed bottleneck.

## Acceptance and publication

Complete implementation, meaningful deterministic regression source,
documentation and independent review before one consolidated verification cycle.
Verify success and failure timing, original return/exception behavior, fixed
bounded output and the operation boundaries. Batch real failures before affected
reruns; reuse valid unchanged evidence and warm compiler products where allowed.

Retain normal staged hooks, strict coverage, exact hosted CI, independent local
and official audits, actual Main reuse and downstream checks. Report total elapsed
time including setup, reviews, waits, failures, evidence transfer and publication.
Forty-five minutes is a performance goal, not a renewable operation deadline.
Preserve Fuel, the persistent demo, pending/frozen trees, compiler products and
original evidence. Ship checked R21 to Main without a new package, version or tag.
