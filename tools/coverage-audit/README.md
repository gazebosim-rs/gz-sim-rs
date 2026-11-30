# Production coverage audit

Use this standalone Rust tool to count which measured regions belong to production code when unit tests share a source file with the implementation. It reports regions, lines and executable changed lines for each crate and the workspace. A count pair contains the covered count followed by the measured total. The release verifier runs the production audit and its original whole-file checks on every profile.

## Run a profile

Use a clean checkout of the exact source commit listed in the profile summary. Its Git history must contain the recorded comparison base. Supply four artifacts from the same run and profile. The full LLVM JSON export must include functions and their region arrays. The owned JSON export supplies the registered filenames and LLVM file summaries. The owned LCOV supplies executable line counts. The release summary identifies the commit, comparison base and registered totals.

Run the audit from a checkout containing the developer tool.

```bash
cargo run --release --locked --manifest-path tools/coverage-audit/Cargo.toml -- \
  "$SOURCE_CHECKOUT" headless "$FULL_EXPORT" "$OWNED_EXPORT" "$OWNED_LCOV" "$SUMMARY" \
  > headless-production.json
```

For release qualification, pass `--check` immediately before `"$SOURCE_CHECKOUT"`. The tool writes the complete JSON report first, then returns a failing exit code listing every workspace or crate metric that falls at or below 95%. A profile with no executable changed lines skips just that metric. Run this check alongside the registered verifier for each release profile.

Use `renderer` for the renderer profile. In the archived profiles these inputs were `proto-coverage.json`, `coverage.json`, `coverage.lcov` and `summary.json`, respectively. Use `sha256sum "$FULL_EXPORT" "$OWNED_EXPORT" "$OWNED_LCOV" "$SUMMARY"` to check the input identities against the archived receipt. The tool accepts both the multi-profile hosted summary and the single-profile renderer summary. An exit status of zero means the counts reconciled. For a strict coverage target above 95%, a metric requires at least `total * 95 / 100 + 1` hits using integer division when the total is positive.

```bash
cargo test --locked --manifest-path tools/coverage-audit/Cargo.toml
```

## Inspect an in-progress release profile

The verifier calls `--check --current` with the current source root, profile
name, full LLVM JSON, owned LLVM JSON, owned LCOV and `production-selection.json`.
The selection records the checked file ownership and changed-line numbers for
that run. This form works against a Git-free staged tree and uses its recorded
diff. The archive form independently reconstructs the diff from Git and
reconciles registered summaries. Use it to reproduce completed release receipts.

## Ownership and reconciliation

- The Rust syntax tree identifies functions, methods, impls and inline modules that require `cfg(test)`, and functions with `#[test]`. An `all` predicate requires testing if one operand does, and an `any` predicate requires testing only when every alternative does. A test-only external module can own its entire file. The audit follows module paths and literal Rust source includes from workspace library, binary and build-script targets under all feature configurations. A file reachable in that graph retains production ownership. The one recognized generated include is the registered `gz-sim-proto` Cargo output facade.
- Test-only expressions inside production functions, mixed predicates such as `cfg(any(test, feature = "normal"))`, and functions that overlap a production span count toward production. A boundary line shared with another declaration also counts toward production. Names containing `test` carry no ownership information. The module walk analyzes authored Rust source. A procedural macro that manufactures additional module imports would require independent review. An unresolved external module on the production path, conditional module attribution or unknown dynamic Rust include requires inspection.
- A supported function contains code regions in one source file. Generic instantiations sharing the same source start span contribute LLVM's maximum measured and covered counts for that function group. All instances must qualify for test-only ownership. The separate file tally lists source regions that no instance executed. This ranking can be smaller than the difference between the measured and covered counts.
- The tool reconstructs LLVM's per-function line segments, including nested regions spanning several lines. It compares every registered file's region and line totals with its LLVM summary. Executable changed lines come from the intersection of the profile's LCOV records and zero-context Git diff hunks. It then compares every registered crate and workspace metric with the release summary. Unsupported mapping kinds, aliases, missing coverage inputs and mismatches stop the report.

## Validated archive

Both profiles were reproduced from commit `4d92c72d02602a54b86e868d690ec038e18f81d7` against base `dddf1f4284557c420e384d263a4365b2153dfde2`. The independent audit matched every crate's production, test-only and registered totals across all three metrics.

| Profile | Crates | Owned files | Production regions | Production lines | Production changed lines | Region hits needed to exceed 95% |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Headless | 13 | 640 | 206,493 / 218,155 | 131,342 / 136,859 | 99,140 / 102,999 | 755 |
| Renderer | 13 | 274 | 98,995 / 104,296 | 64,746 / 67,140 | 33,608 / 34,840 | 87 |

The validation receipt includes the four input SHA-256 digests for each profile, each crate's expected production totals and both workspace splits. [Archived reference counts](validation/4d92.json)

Both the live verifier and the archived audit also reproduced commit `24e3f6f`
for every crate and metric. The headless workspace had 207,295 of 218,565
production regions and 244,923 of 257,541 whole-file regions. The renderer
workspace had 99,007 of 104,296 production regions. The production check exposed
CPU region shortfalls in Rapier, scene and CLI that their whole-file percentages
hid. [Exact CPU and renderer counts](../../docs/measurements/local-manipulation/physics-mvp-24e3f6f-full-profiles.json)
