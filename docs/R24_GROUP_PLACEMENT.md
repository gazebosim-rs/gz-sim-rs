# R24: stagger workload groups across existing CI shards

R23 is accepted at Main `4786de48b6f2be17c7b5357f210ee7eef8b25ea6`.
Its hosted run 51001438733/1 passed in 26m51s, five seconds slower than R22.
Renderer compilation, object-owner diversity and artifact transfer variation
prevent a claim that R23 improved whole-cycle time.

## Bounded change

The current longest-estimated-work assignment starts each of the three groups
with identical shard loads and tie-breaking. Their longest units therefore all
land on shard one. Keep that assignment unchanged, then apply these fixed maps:

| Group | Logical labels 0, 1, 2, 3 become |
| --- | --- |
| CLI | 0, 1, 2, 3 |
| Primary | 0, 2, 3, 1 |
| Scene | 0, 3, 1, 2 |

Each map fixes zero and permutes the other three labels. Preserve the complete
unit roster, IDs, order, commands, source identity, cases, cost estimates and
per-group load multiset. Keep whole integration tests intact, including terrain
cold/reset comparisons and all 27 pressure scenarios. No additional process,
worker, runner, memory allowance or physical workload is introduced. Auxiliary
qualifications and their reserve remain on shard zero.

Both producer and finalizer use the existing canonical assignment helper. The
independent audit reconstructs the maps separately; it must continue rejecting
omitted, duplicated, substituted or wrong-owner unit/object evidence. Cover all
three maps, empty rosters, reordered input, fixed-zero behavior, complete unit
union and unchanged per-group load multiset in meaningful regression tests.

## Acceptance and timing

Finish implementation, regression source, documentation and independent review
before one consolidated normal verification cycle. Preserve staged hooks, strict
coverage, exact hosted CI, independent local and official audits, normal Main
publication, exact reuse receipts and downstream checks. Warm compiler products
may be reused; historical source-only recovery approvals do not admit this
behavior change. Preserve referenced executables before verification.

This is a modest placement refinement, not a promised speedup. Existing static
cost maxima change by less than 0.1%. Summing R23's overlapping observed unit
durations suggests different contention placement, but those sums are neither
CPU work nor predicted wall time. Compare actual producer, workflow and inclusive
delivery times with R23; identify compilation, network and runner differences.
Retain any regression honestly. Forty-five minutes remains a performance goal;
finite per-operation and cleanup deadlines remain mandatory. Preserve Fuel, the
persistent demo, pending/frozen worktrees and all original evidence. No new tag,
package, physics capability or browser qualification is selected by this change.
