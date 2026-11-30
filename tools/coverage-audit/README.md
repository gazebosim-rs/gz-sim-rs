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

## Collect Linux counters for each executable

After Cargo exits, collect the raw process counters and the exact binaries reported by Cargo. The Linux collector reads their ELF notes and coverage sections. It uses the LLVM tools distributed with the same Rust compiler as the coverage run, plus `zstd`.

```bash
cargo run --release --locked --manifest-path tools/coverage-audit/Cargo.toml \
  --bin gz-coverage-collect -- request.json evidence
```

Supply absolute paths in the JSON request. `llvm_bin` is the verified LLVM tools directory. `selected` is the ordered list of executables used for the original export. `cargo_filenames` contains the output filenames from the original compiler-artifact messages, including each custom-build target. `raw_inputs` names the newline-delimited raw profile list used by LLVM for the merged profile. `source`, `selection`, `full_json`, `owned_lcov` and `merged_profile` identify the original qualification inputs. Include `source_commit` when checking an exact Git checkout.

The new output directory contains `manifest.json`, compressed ELF coverage maps, one sparse indexed profile per observed build ID, and `provenance.json` with SHA-256 hashes of the original objects and counters. Selected executables with zero observations contribute every available map. A feature-disabled test executable can have none of the three LLVM coverage sections. When its build ID also has zero input profiles, the collector retains the original ELF in compressed form and records its selected paths, build ID, SHA-256, size and section inspection in `provenance.json` under `selected_without_coverage_sections`. The original can be independently decompressed and inspected. Partial maps and observed executables missing a map fail collection. Other declared Cargo executables enter the evidence when LLVM reports their build IDs in process counters. The collector rejects ambiguous inputs before publishing the directory.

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

## Reconcile coverage by executable

A merged LLVM export can report a function as uncovered when a different executable exercised its body. The object-evidence audit reads each ELF alongside its own counters. It checks the original and observed totals independently.

```bash
cargo run --release --locked --manifest-path tools/coverage-audit/Cargo.toml -- \
  --check --object-evidence /absolute/path/to/manifest.json > object-evidence.json
```

Omitting `--check` lets a completed measurement below 95% return successfully. Missing inputs, incompatible mappings and incomplete counter evidence always stop the audit. With `--check`, all original and observed per-crate and workspace measurements must pass the existing line, region and changed-line requirements.

Supply these manifest fields:

| Field | Input |
| --- | --- |
| `source` | Root of the exact checked source tree. |
| `source_commit` | Optional full Git commit. When supplied, the audit checks it and the tracked production sources before and after measurement. The surrounding verifier binds the contents of a Git-free staged export. |
| `selection` | The profile's registered file owners and changed-line selection. |
| `full_json`, `owned_lcov` | Original full function-level LLVM JSON and the registered LCOV records. |
| `merged_profile` | Complete independently merged indexed counters from the original processes. |
| `objects` | Array of objects with `elf`, GNU `build_id` and a `profiles` array of indexed-counter file paths. A zstd-compressed ELF may be supplied. Optional `elf_sha256` checks the uncompressed ELF bytes. Retain the original executable, or its hash and the provenance of the extracted coverage sections. |

Use absolute paths. Every executing object must have exactly its own build ID in each of its supplied counter files. An unexecuted object in the original graph receives an explicitly empty profile. The complete build-ID set and the entire function/hash/counter record multiset must reconcile with the independent merged profile. Every positive sparse function record must have a positive mapping in its own ELF.

A region hit is credited only when an identified executable's own profile reports it for the same symbol and ordered source coordinates. Distinct generic instances retain their independent observations and LLVM source-group maximum. The line and region denominators are checked per file, including source-identified test code. The changed-line executable domain must also match the original LCOV. Cargo custom-build targets can appear under both the real build script's symbol and a test harness's symbol for the same source. Each extra build-script symbol requires an identical, registered, same-file layout. The two symbol identities are kept separate until calculating the source-group totals.

On the native worker campaign at `769e7896`, both object orders reproduced all 155 file denominators and increased the measured production hits by 18, to 46,760 of 49,566 regions. The two region gates remained below target. This course covers the worker crate within one CPU configuration. [Native campaign measurements and input hashes](validation/object-evidence-769.json)

The RC6 CPU export warned about 13,800 mismatching function mappings. LLVM
skips a mapping whose hash mismatches, and retains the first surviving
mapping for a symbol and source file list. An older build-ID-matched CPU
archive reproduced 11,711 zero-hash warnings from 69 distinct names. RC6 also
contained genuine executed functions whose source regions were reported as
uncovered. Its archived counters and reports identify those discrepancies;
individual CPU executable maps are required to reconcile a corrected score.
[RC6 counts, limitations and LLVM implementation](validation/rc6-object-mismatch.json)

The full archived CPU run at `7e5806ae` supplied all 14,939 raw profiles and 1,954 original Cargo filenames. Of its 877 original export targets, eight feature-disabled test executables contained no coverage sections and had no recorded counters. Their original bytes and identities are retained. The collector included one executed Cargo build script outside the original target list. The reconciler independently checked 870 mapped executables and all 579 measured build IDs. It recovered 121 previously hidden production regions across the workspace, including 62 in the worker crate. All original region denominators matched. The complete pass took about seven minutes on the qualification workstation. [Counts, timings and input hashes](validation/full-headless-7e5806a.json)

On the separately built renderer profile of the same revision, 8,621 process profiles identified 543 executed binaries. All 893 measured executable maps reconciled. Independently pairing the original counters with their own maps recovered 38 production regions and 46 production lines across 274 owned files. The production denominator remained 104,258 regions. [Renderer counts and input hashes](validation/full-renderer-7e5806a.json)
