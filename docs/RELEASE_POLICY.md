# Source releases from Main

A release tag must identify a commit contained in authoritative `origin/main`.
An older Main ancestor is eligible; a locally named or stale tracking branch is
not evidence. The tag must match the version in that commit's workspace
`Cargo.toml`. Existing annotated and lightweight tags are supported. Stable
release names use `vMAJOR.MINOR.PATCH` without leading zeroes.

Run the `source-release-admission` workflow manually **from Main**, supplying the existing
tag and the successful downstream push run for that tag. The workflow checks out
trusted Main code, not the tag's scripts. `scripts/release_guard.py` fetches Main
and the tag from the canonical repository, checks ancestry and the tagged version,
then validates all four downstream matrix jobs and their actual tag checkout
commands. A run for a similarly named branch does not qualify. Before completing admission
it rereads the live references and rejects any movement. Missing API data, failed
network reads, incomplete jobs and failed checks stop publication. Normal staged
hooks, full qualification and independent audits are still required; this guard
does not replace them.

The following admission command is mandatory before the separate reviewed
publication procedure (replace the run ID with the actual tagged downstream run):

```sh
python3 scripts/release_guard.py --tag v2.2.0 --downstream-run RUN_ID
```

The workflow and script are read-only admission gates, not publishers. They never
create, move or delete release tags or GitHub Releases. The script removes only
its uniquely named internal fetch refs and does not execute tagged product code.
A passing result does **not** authorize publication: the coordinator must still
verify the exact commit's successful simulator qualification (or the maintained
eligible exact Main-reuse proof), all applicable downstream checks, and the
independently reviewed local/official audits under the existing release procedure.
Only after those gates pass may the coordinator publish through the normal reviewed
procedure. The guard does not accept a caller-supplied claim of audit success.

## Preserve the trusted review cache scope

Use the existing durable review branch
`review/r33-shared-aisle-coverage-20261224` for the next qualified candidate and
subsequent releases. Its name records its original purpose; it is now the shared
review qualification branch. Fetch and verify its live tip before publication,
then push only a reviewed descendant with a normal fast-forward. Never force
push, reset or delete it to recover a cache. If its tip has advanced, preserve
that work and integrate it before final verification. Failed candidates remain
in history; corrections are descendants, with fresh affected qualification.

GitHub build caches are scoped to their creating branch and the default branch.
A new sibling review branch cannot restore the prior review branch's archives.
Exact qualification reuse on Main deliberately skips compilation and cache saves,
so Main reuse does not promote review caches into the default-branch scope.
Keeping the review branch preserves access to available compatible archives
without copying compiler products, changing trust boundaries or repeating tests.

This is build acceleration only. Keep exact source/run authentication, all
normal hooks, coverage, hosted checks and independent audits. Existing cache
keys, compatibility fingerprints, single-writer rules, admission, exclusions and
finite watchdogs remain unchanged. A cache miss still runs fresh verification;
cache presence does not establish a passing result. This does not guarantee
retention or the 45-minute performance goal. See
[R36 cache diagnosis](R36_CACHE_SCOPE.md) for the measured evidence and limits.

## Server policy

The reviewable API bodies are `.github/rulesets/release-tags.json` and
`.github/rulesets/main-history.json`. Repository administrators must install them
and verify server readback; committing these files alone does not enable policy.
The tag rules cover **all future tag names**, including legacy naming conventions,
so an arbitrary tag cannot evade the ancestry check. Existing tags remain immutable.
The release tag rules require the `release-main-ancestry` status from the GitHub
Actions application (integration15368), enforce it on tag creation, and disallow
updates/deletions without bypass actors. Main history disallows force updates and
deletion so a certified ancestor stays in Main history. Existing tags and their
original qualification records remain unchanged.

`release-main-ancestry.yml` runs on Main pushes and explicit dispatch. Its job
has no skip predicate: the script fails unless the actual repository/ref/SHA
identify Main and the selected commit is contained in freshly fetched Main.
The normal sequence is Main integration, a successful Main certificate, immutable
tag creation, exact tagged downstream success, then the Main-dispatched admission
workflow and separately reviewed publication. A release tag cannot be used to publish an unintegrated review candidate.

These controls prevent routine off-Main tag creation and guard the normal release
workflow. They are not an absolute security boundary against repository
administrators or authorized workflow editors. An administrator can alter policy;
the required status pins the Actions application, not a unique workflow identity,
so an authorized workflow editor can intentionally forge the context with another
workflow. Dedicated application or required-workflow identity enforcement would
be needed to isolate that threat. Tag rules also do not independently authorize or
validate every GitHub Release edit against an already existing tag. Use the guarded
admission and full reviewed publication procedure; do not treat ad hoc release
API/UI operations as qualified publication.


## Hosted job-log retrieval

Admission uses the maintained bounded Actions log reader for the exact four
consumer jobs. It accepts only HTTPS GitHub Actions storage redirects, sends
bearer credentials only to the GitHub API, and rejects missing, oversized or
truncated logs. The admission retains its original deadline and ten-second
cleanup reserve. HTTP failures report the status without printing signed URLs,
credentials or response bodies; command failures report only exit/status codes.
The CLI uses existing gh authentication when no workflow token is present.

The two original hosted failures for Main75ba remain failed historical records.
Their traceback omitted captured stderr, so their precise HTTP/transport cause
was not established. Replacing that retrieval path is qualified by fresh hosted
admission, not by relabeling those attempts as successful. Accepted product
checks remain attached to their original source; the bounded tooling correction
must prove unchanged product inputs and run fresh tooling regressions.


For this bounded correction only, verification may reuse product qualification
from accepted Main `75ba30f8e69c0b64982e1b214e85859797da22d2` and original full
review run `51268423587/1`. The candidate must be its direct child, preserve every
product/build blob and mode, and differ only in the reviewed release-tooling
adapter, regressions and documentation. The normal staged hook authenticates
original normal, staged, local-audit and official-audit records and executes fresh
affected regressions. Hosted required steps authenticate the original complete
fifteen-job qualification; the ordinary job also exercises actual tag admission.
Failure to authenticate this bounded route fails the job instead of silently
launching a full product run. The final Main-dispatched admission must pass.

This route does not qualify new product changes, create a new release, transfer
browser waivers, or turn previous failed runs into passes. Product test counts
and strict coverage remain evidence of the original accepted source; fresh
release-tooling checks are reported separately.
