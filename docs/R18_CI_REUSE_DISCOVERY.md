# R18: reliable exact-commit CI reuse discovery

R17 is accepted at Main `6e47c5eb63c22a423121337328340fa503084b56`.
Its complete review run passed, but Main repeated all fifteen jobs because the
filtered workflow run listing omitted that successful dispatch. The repository
exact-SHA listing included it, and the retained run passed the existing proof
predicates. R18 corrects candidate discovery, not qualification requirements.

## Bounded change

Request one repository run page with the exact commit SHA and `per_page=20`.
Do not filter by status on the remote endpoint. Inspect at most twenty returned
rows, apply the existing strict review-run eligibility predicates locally, then
inspect complete proof for at most three eligible review candidates. Unrelated
workflows, Main runs and incomplete candidates cannot consume the proof budget.
Keep exact workflow, repository, commit, review branch, prior-run chronology,
explicit attempt, job and artifact checks. Unknown or incomplete evidence still
falls back to full qualification. Preserve API/output/time/resource bounds and
historical recovery rules; no pagination, token change or new reporting service.

Keep measured-cost shard assignment and every product test unchanged. Correct
TESTING.md's stale hash-bucket description to match accepted R17 behavior.
Use the existing remote review branch nonforced to retain branch cache access.

## Acceptance

Complete implementation, regression source, documentation and independent Source
review before one consolidated required verification cycle. Exercise mixed run
lists, successful dispatch discovery, the twenty-row/three-eligible bounds and
rejection of invalid identities and incomplete proofs. Preserve the normal hook,
strict coverage, exact hosted CI and independent local/official audits. Confirm
actual Main reuse from its completed jobs and logs; do not infer it from a local
unit test. Report complete elapsed time, queue/build/transfer costs and failures.
The under-45-minute target remains a goal, with finite operation guards intact.

This orchestration-only change introduces no package, version, viewer or product
claim, and does not change installed/browser applicability. Preserve Fuel, the
persistent demo, frozen/pending trees, compiler products and original evidence.
