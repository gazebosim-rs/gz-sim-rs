# R23: balance unchanged pressure scenarios

R22 is accepted at Main `85edf3b56c74d6725653427cc2779a3ac3cbbb4b`.
Its authenticated headless receipts measured the half-millisecond pressure matrix
at 636.01 seconds and the historical matrix at 288.21 seconds, running concurrently.
The full headless build took 0.59 seconds. Compilation is not the dominant cost.

## Bounded change

Partition the five half-millisecond and four historical friction/load cells into
nine explicit test entry points. Each retains observe, direct and guarded modes:
all 27 physical scenarios run their original cold/reset comparisons and exact
outcome and visual-frame equality assertions. Extract existing cell behavior
without changing fixtures, time steps, duration, forces, friction or tolerances.
Keep legacy aggregate entry points for manual use; qualification runs only the
explicit cell roster, never both aggregates and cells.

Run those cells through the maintained two-worker process pool. Preserve shared
process limits, original deadlines, output bounds, cancellation and child reaping.
Cargo leases represent concurrent slots, not cases: retain both leases until the
whole two-worker batch joins, or release a lease only when its worker has no more
work and its last child is reaped. Never return a slot token after each cell.

Keep auxiliary ownership on shard zero. Exact roster validation rejects missing,
duplicate, reordered or aggregate-plus-cell evidence as appropriate to its
canonical receipt order. Preserve each process command, source/executable hashes,
stdout/stderr and RAW counters, with independent closure against the expected
matrix. No test retirement, coverage exclusion or assertion weakening is selected.

## Acceptance and timing

Complete implementation, meaningful regression source, documentation and
independent review before the required consolidated normal and hosted checks.
Keep strict coverage, local and official evidence audits, normal publication and
actual Main reuse/downstream proof. Reuse valid unchanged checks and warm builds.
Batch genuine failures before rerunning only affected checks. Preserve original
failures, Fuel, the persistent demo, pending trees and verification evidence.

Compare actual pressure and whole-cycle durations against R22. Concurrent case
durations cannot be summed as wall time. The arithmetic balance of the old two
cases is an opportunity, not a promised speedup; ordinary renderer terrain tests
may become the next bottleneck. Report inclusive delivery time. Forty-five minutes
remains a goal, while finite per-operation fault and cleanup deadlines stay fixed.
After acceptance, use the measured remaining work to select and complete R24.
