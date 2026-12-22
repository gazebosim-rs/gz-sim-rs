# R20: actionable bounded CI authentication

R19 is accepted at Main `839a6cd807f9947660d66f5df082437e9364fe09`.
Its successful hosted cycle took 35m33s and Main reused all fifteen review jobs
in 36 seconds. Recorded delivery including tracker closeout took 109.9 minutes,
plus initial inspection. One prior hosted attempt failed after 28m40s at core
input authentication; the original API cause was suppressed and remains unproven.
Fresh metadata subsequently passed the same validator. Preserve that failed run.

## Bounded change

Make mandatory CI input-authentication failures actionable without logging tokens,
request URLs, response bodies or arbitrary exception text. Distinguish bounded
API transport/service failures from malformed API data and rejected proof.
Use narrowly classified transient retries within the existing original
30-second lookup budget and enclosing operation deadline. Each request remains
bounded; retrying must not reset either deadline or relax any size limit.

Identity, provenance, index digests, job/attempt and artifact checks remain
unchanged and fail closed. Permanent HTTP errors, certificate errors, malformed
or oversized responses, and rejected proof must not gain a retry-to-accept path.
Keep optional Main lookup fallback distinct from mandatory input authentication.
Do not add a recovery framework, reuse consumed recovery approvals or join
producer evidence across attempts. Preserve R19 shared compiler caches and all
independent fresh coverage cohorts.

## Acceptance and publication

Complete implementation, meaningful deterministic regression source, documentation
and independent Source review before one consolidated required verification cycle.
Batch genuine failures before affected reruns. Reuse valid unchanged evidence and
warm compiler products where maintained gates permit; never label failed evidence
as successful. Retain normal staged hooks, strict coverage, hosted CI, independent
local and official audits, actual Main reuse and downstream checks.

Report inclusive elapsed time, including setup, reviews, failed attempts, waits,
evidence collection and publication. Forty-five minutes is a performance goal,
not permission to renew an active watchdog or omit a gate. Preserve Fuel, the
persistent demo, frozen/pending worktrees, compiler products and original evidence.
The milestone is checked R20 publication to Main; no new package, version or tag.
