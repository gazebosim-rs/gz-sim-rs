# R26: retain Cargo executable aliases within the existing cache budget

The R25 hosted run `51169086673/1` restored compiler caches in all thirteen
producer jobs, but core renderer shard zero still spent 13m52s building.
Its retained Cargo JSON reports 593 fresh library artifacts, while 209 example,
110 integration-test and 36 binary artifacts were non-fresh, alongside seven
library artifacts. These are artifact events, not unique packages. The evidence
supports investigating final outputs; it does not establish why every artifact
was rebuilt or attribute all build time to cache selection. Changed walking
source legitimately invalidated part of the graph.

The existing archive selector charges each executable path against its 8 GiB
renderer / 6 GiB headless ceiling. Cargo also creates direct and hashed output
paths as hardlinks to the same inode. GNU tar stores that body once, but the old
selector charged it twice and could retain only one required path. That wastes
retention capacity and can force Cargo to relink an otherwise reusable output.

R26 groups eligible paths by device/inode, ranks each group by its best existing
priority, and retains or excludes every alias together. The body is charged
once. Equal contents in different inodes still consume separate capacity.
Current Cargo-graph authentication and stale-variant exclusion run first. The
existing role byte ceilings, raw inventory bound, path/ownership checks, save
watchdogs and cache identity stay intact. Libraries/build scripts are unchanged;
no on-disk compiler product or evidence is deleted. This changes build-only
archive selection, never qualification-outcome reuse or test/coverage gates.

A read-only inventory of the retained local warm namespace during implementation
found 38 renderer hardlink groups representing 606,983,568 duplicate-path bytes
and eleven headless groups representing 363,881,016 duplicate-path bytes. This
inventory includes historical variants, so these figures are upper bounds on
potential savings in that inventory, not measured hosted savings or speedups.
The maintained regression suite now covers exact-budget current Cargo graph
admission, all-or-none alias selection, distinct identical-content inodes and
actual GNU tar creation/extraction preserving both names and their inode link.

Validation is pending the single consolidated release cycle. Compare recorded
build durations and full wall time against R25; retain source/runner differences
and changed-workload caveats. Do not promise the 45-minute goal from this change
alone. The first new run restores an older archive; improvements to the saved
archive primarily benefit the next eligible restoration.

## Exact release-version storage compatibility

The owned 2.2.0 version bump reuses the maintained exact-input projection.
The workspace manifest projects onto the existing accepted 2.0 storage identity
only when reverting that one version yields its pinned full-byte hash. The
lockfile projects onto the accepted 2.1 full-byte hash only when all 21 listed
owned packages change uniformly from 2.2.0 to 2.1.0, with no registry source,
missing/duplicate packages or other byte changes. The newer zip dependency is
preserved; the lock is never projected onto the older 2.0 dependency graph.
Actual source hashes and Cargo inputs remain unchanged. Cargo recompiles changed
owned packages and versions while retaining reusable upstream dependencies.
Regression source covers actual checkout pins, same namespace/product retention,
and version, dependency, checksum, ownership and mixed-version rejection. This
permits warm storage reuse without copying or evicting the old namespace; it does
not reuse test outcomes or make a release-version rebuild disappear.
