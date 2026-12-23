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
