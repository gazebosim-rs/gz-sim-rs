# R36: preserve the review branch compiler-cache scope

## Observed cause and bounded correction

The v2.4.0 qualification run `51477157577/1` used the existing branch
`review/r17-verification-balance-20261221` at `5a096583`. Its headless and renderer
restores obtained compatible v2.3.0 archives, approximately 3.10 GB and 3.31 GB.
The v2.5.0 qualification run `51619755741/1` moved to the new sibling branch
`review/r33-shared-aisle-coverage-20261224` at `74ca0c84`. Both examined restores
missed every compatible key. Their native/compiler fingerprint was unchanged;
the fallback keys still allowed the prior input generation.

The completed v2.5 logs confirm successful admitted saves of both headless and
renderer compiler products. Main run `51650766181/1` reused the exact reviewed
qualification and therefore skipped compilation and cache saves. GitHub caches
from a sibling review branch are not visible to a new review branch, and this
Main path does not seed default-branch compiler caches. GitHub documents these
[branch scope restrictions](https://docs.github.com/en/actions/reference/workflows-and-actions/dependency-caching#restrictions-for-accessing-a-cache).
Changing the review branch each release therefore loses access to those
compatible review caches.

The bounded correction is to keep `review/r33-shared-aisle-coverage-20261224` as
the durable review qualification branch. Its verified initial tip is the
published v2.5.0 commit `74ca0c844ee28ef770108a28c8a1204d6391d651`.
Use only normal fast-forward pushes of reviewed descendants. Preserve intervening
work and failed candidates; integrate rather than rewrite history. This follows
the existing `review/` trust policy and needs no cache transport, new workflow,
new outcome-reuse exemption or repeated test run. The historical branch name is
intentional so the existing cache scope remains accessible.

## Retention limits

The read-only cache inventory during v2.6 implementation contained seven entries:

| Scope and purpose | Entries | Compressed bytes |
|---|---:|---:|
| Main downstream consumer caches | 6 | 8,010,657,334 |
| Current review headless simulator cache | 1 | 3,114,506,113 |
| Total | 7 | 11,125,163,447 |

No Main simulator cache or renderer cache was present. The v2.5 renderer save
succeeded at 16:30:52 UTC on 2026-12-24, but that entry was absent from this later
inventory. These observations establish availability and substantial storage use,
not the cause of removal. The repository cache-policy API returned 404, so no
repository quota or eviction mechanism is asserted. No cache, compiler output,
verification evidence, pending work or live demo was deleted or changed.

Keeping the branch should make an existing compatible headless entry eligible;
it cannot recover the missing renderer archive or guarantee retention. Do not
claim the upcoming hosted run is fully warm before examining its actual restore
logs. Cache service availability, runner images and compatible fingerprints can
still cause legitimate misses.

## Measurement and unchanged gates

Record actual restore hits/misses, compilation, producer/aggregation durations
and complete elapsed time including retries, setup, audits and cleanup. The
v2.5 full hosted run took 60m26s versus v2.4's 43m24s. These runs had different
source and cache conditions, so their difference is not a controlled speedup
measurement. A warm full cycle below 45 minutes remains a goal, not a waiver.

This change is operational documentation only. It leaves every test, threshold,
cache key, exclusion, byte ceiling, trusted save admission, single writer,
source timestamp check and exact-result reuse gate unchanged. Source review
precedes the release's consolidated checks; a separate suite rerun would not
validate GitHub branch cache accessibility. Acceptance requires the actual new
hosted cache logs and the ordinary release qualification evidence.
