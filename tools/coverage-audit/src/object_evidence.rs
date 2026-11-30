// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent cross-check. An observation must come from counters bearing its ELF's build ID.
use super::{
    Current, Export, Function, Metrics, Region, Scope, Split, failed_metrics, json, lines, output,
    relative, targets,
};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
    process::Command,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Manifest {
    source: PathBuf,
    source_commit: Option<String>,
    selection: PathBuf,
    full_json: PathBuf,
    owned_lcov: PathBuf,
    merged_profile: PathBuf,
    objects: Vec<Object>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Object {
    elf: PathBuf,
    elf_sha256: Option<String>,
    build_id: String,
    profiles: Vec<PathBuf>,
}
#[derive(Deserialize)]
struct Map {
    functions: Vec<NamedFunction>,
    files: Vec<super::Source>,
}
#[derive(Deserialize)]
struct NamedFunction {
    name: String,
    #[serde(flatten)]
    mapping: Function,
}
struct Expected {
    path: PathBuf,
    regions: Vec<Region>,
    hits: Vec<bool>,
    seen: bool,
}
type LineMap = BTreeMap<PathBuf, BTreeMap<u64, bool>>;
type Layout = BTreeMap<String, Expected>;

fn take_map(doc: Export<Map>) -> Result<Map> {
    let [unit] = doc
        .data
        .try_into()
        .map_err(|_: Vec<Map>| anyhow::anyhow!("expected one export"))?;
    Ok(unit)
}

fn registered_path(root: &Path, filename: &str, selection: &Current) -> Option<PathBuf> {
    let local = Path::new(filename)
        .canonicalize()
        .ok()
        .and_then(|p| p.strip_prefix(root).ok().map(Path::to_path_buf));
    let path = local.or_else(|| relative(filename).ok())?;
    selection.files.contains_key(&path).then_some(path)
}

fn verify_source(root: &Path, commit: &str) -> Result<()> {
    ensure!(
        commit.len() == 40 && commit.bytes().all(|b| b.is_ascii_hexdigit()),
        "invalid source commit"
    );
    ensure!(
        output(
            Command::new("git")
                .current_dir(root)
                .args(["rev-parse", "HEAD"])
        )?
        .trim()
            == commit,
        "measurement source commit differs"
    );
    let dirty = output(Command::new("git").current_dir(root).args([
        "status",
        "--porcelain",
        "--untracked-files=all",
        "--",
        "Cargo.toml",
        "Cargo.lock",
        "crates",
    ]))?;
    ensure!(
        dirty.is_empty(),
        "measurement sources differ from the declared commit"
    );
    Ok(())
}

fn check_digest(path: &Path, expected: &str) -> Result<()> {
    let mut hash = Sha256::new();
    std::io::copy(&mut fs::File::open(path)?, &mut hash)?;
    ensure!(
        format!("{:x}", hash.finalize()) == expected,
        "object SHA-256 differs: {}",
        path.display()
    );
    Ok(())
}

fn scratch_bytes(dir: &Path) -> Result<u64> {
    let mut sum = 0;
    for f in fs::read_dir(dir)? {
        sum += f?.metadata()?.len();
    }
    Ok(sum)
}

fn build_ids(llvm: &Path, profile: &Path) -> Result<BTreeSet<String>> {
    let report = output(
        Command::new(llvm.join("llvm-profdata"))
            .args(["show", "--binary-ids"])
            .arg(profile),
    )?;
    let (_, ids) = report
        .split_once("Binary IDs:")
        .context("profile has no binary ID section")?;
    let ids: BTreeSet<_> = ids.split_ascii_whitespace().map(str::to_owned).collect();
    ensure!(
        !ids.is_empty()
            && ids
                .iter()
                .all(|id| !id.is_empty() && id.bytes().all(|c| c.is_ascii_hexdigit())),
        "malformed or missing binary IDs"
    );
    Ok(ids)
}

fn merge(llvm: &Path, directory: &Path, inputs: &[PathBuf], dest: &Path) -> Result<()> {
    ensure!(!inputs.is_empty(), "missing counters");
    let mut list = String::new();
    for path in inputs {
        let path = path.to_str().context("non-UTF8 profile path")?;
        ensure!(!path.contains(['\r', '\n']), "invalid profile filename");
        list.push_str(path);
        list.push('\n');
    }
    let manifest = directory.join("inputs.txt");
    fs::write(&manifest, list)?;
    output(
        Command::new(llvm.join("llvm-profdata"))
            .args(["merge", "--failure-mode=any", "-sparse"])
            .arg(format!("--input-files={}", manifest.display()))
            .arg("-o")
            .arg(dest),
    )?;
    Ok(())
}

fn profile_records(llvm: &Path, path: &Path) -> Result<Vec<String>> {
    let data = output(
        Command::new(llvm.join("llvm-profdata"))
            .args(["show", "--text", "--all-functions"])
            .arg(path),
    )?;
    let mut records: Vec<_> = data.trim().split("\n\n").map(str::to_owned).collect();
    records.sort_unstable();
    Ok(records)
}

fn lcov(root: &Path, selection: &Current, reader: impl BufRead) -> Result<LineMap> {
    let mut result = LineMap::new();
    let mut active = None;
    let mut section = false;
    for row in reader.lines() {
        let row = row?;
        if let Some(name) = row.strip_prefix("SF:") {
            ensure!(!section, "overlapping LCOV sections");
            section = true;
            active = registered_path(root, name, selection);
            if let Some(source) = &active {
                ensure!(
                    result.insert(source.clone(), BTreeMap::new()).is_none(),
                    "duplicate observed LCOV file {name}"
                );
            }
        } else if let Some(data) = row.strip_prefix("DA:") {
            ensure!(section, "LCOV count outside a section");
            if let Some(path) = &active {
                let mut fields = data.split(',');
                let line = fields.next().unwrap().parse()?;
                let count: u64 = fields.next().context("LCOV missing count")?.parse()?;
                ensure!(
                    line > 0
                        && result
                            .get_mut(path)
                            .unwrap()
                            .insert(line, count > 0)
                            .is_none(),
                    "invalid or duplicate LCOV line"
                );
            }
        } else if row == "end_of_record" {
            ensure!(section, "LCOV end without source");
            active = None;
            section = false;
        }
    }
    ensure!(!section, "incomplete LCOV section");
    Ok(result)
}

struct Reference {
    functions: Layout,
    counts: BTreeMap<PathBuf, Metrics>,
    source_names: BTreeMap<String, PathBuf>,
}

fn raw_layout(root: &Path, selection: &Current, reference: Map) -> Result<Reference> {
    let mut claims = BTreeMap::new();
    let mut names = BTreeMap::new();
    for field in reference.files {
        if let Some(path) = registered_path(root, &field.filename, selection) {
            ensure!(
                claims
                    .insert(
                        path.clone(),
                        Metrics {
                            lines: [field.summary.lines.covered, field.summary.lines.count],
                            regions: [field.summary.regions.covered, field.summary.regions.count],
                            ..Default::default()
                        }
                    )
                    .is_none(),
                "reference aliases a registered source"
            );
            names.insert(field.filename, path);
        }
    }
    ensure!(
        claims.keys().eq(selection.files.keys()),
        "reference does not contain the complete selected file set"
    );
    let mut layout = Layout::new();
    for f in reference.functions {
        let m = f.mapping;
        let paths: Vec<_> = m
            .filenames
            .iter()
            .filter_map(|p| names.get(p).cloned())
            .collect();
        if paths.is_empty() {
            continue;
        }
        ensure!(
            m.filenames.len() == 1 && !m.regions.is_empty(),
            "unsupported multi-file or empty function"
        );
        let path = paths[0].clone();
        let hits = vec![false; m.regions.len()];
        ensure!(
            layout
                .insert(
                    f.name,
                    Expected {
                        path,
                        regions: m.regions,
                        hits,
                        seen: false
                    }
                )
                .is_none(),
            "duplicate registered symbol in reference"
        );
    }
    Ok(Reference {
        functions: layout,
        counts: claims,
        source_names: names,
    })
}

fn custom_build_sources(root: &Path) -> Result<BTreeSet<PathBuf>> {
    let md: super::Metadata =
        serde_json::from_str(&output(Command::new("cargo").current_dir(root).args([
            "metadata",
            "--locked",
            "--no-deps",
            "--format-version=1",
        ]))?)?;
    let mut sources = BTreeSet::new();
    for pkg in md.packages {
        for target in pkg.targets {
            if target.kind.iter().any(|k| k == "custom-build") {
                sources.insert(
                    target
                        .src_path
                        .canonicalize()?
                        .strip_prefix(root)?
                        .to_owned(),
                );
            }
        }
    }
    Ok(sources)
}

fn same_shape(a: &[Region], b: &[Region]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(a, b)| a[..4] == b[..4] && a[5..] == b[5..])
}

fn confirm_executed_symbols(
    llvm: &Path,
    profile: &Path,
    functions: &[NamedFunction],
) -> Result<()> {
    let mapped: BTreeSet<_> = functions
        .iter()
        .filter(|f| f.mapping.regions.iter().any(|r| r[4] > 0))
        .map(|f| f.name.as_str())
        .collect();
    let mut seen = BTreeSet::new();
    for record in profile_records(llvm, profile)? {
        if record.is_empty() {
            continue;
        }
        let (name, counters) = record
            .split_once('\n')
            .context("malformed sparse LLVM record")?;
        ensure!(
            counters.starts_with("# Func Hash:\n") && seen.insert(name.to_owned()),
            "unsupported record or multiple positive CFG hashes for {name}"
        );
        ensure!(
            mapped.contains(name),
            "executed symbol has no positive mapping in its own ELF: {name}"
        );
    }
    Ok(())
}

// A physical hit is admitted only at the same coordinates, in the same symbol
// and file. Generic instantiations remain separate until LLVM's source-group
// maximum is applied. A missing or additional shape makes this proof incomplete.
fn observe(
    layout: &mut Layout,
    names: &BTreeMap<String, PathBuf>,
    builds: &BTreeSet<PathBuf>,
    functions: Vec<NamedFunction>,
) -> Result<()> {
    let mut instances = BTreeSet::new();
    for f in functions {
        let m = f.mapping;
        let paths: Vec<_> = m
            .filenames
            .iter()
            .filter_map(|p| names.get(p).cloned())
            .collect();
        if paths.is_empty() {
            continue;
        }
        ensure!(
            m.filenames.len() == 1 && instances.insert(f.name.clone()),
            "duplicate or multi-file observed function"
        );
        if !layout.contains_key(&f.name) {
            // Cargo's actual custom-build executable and a source-including
            // test harness have different symbols for the identical build.rs.
            // Preserve both identities and combine them only at source-group tally.
            ensure!(
                builds.contains(&paths[0])
                    && layout
                        .values()
                        .any(|v| v.path == paths[0] && same_shape(&v.regions, &m.regions)),
                "additional observed function without an identical registered custom-build shape: {}",
                f.name
            );
            let mut original = m.regions.clone();
            for r in &mut original {
                r[4] = 0;
            }
            layout.insert(
                f.name.clone(),
                Expected {
                    path: paths[0].clone(),
                    regions: original,
                    hits: vec![false; m.regions.len()],
                    seen: false,
                },
            );
        }
        let entry = layout.get_mut(&f.name).unwrap();
        ensure!(
            entry.path == paths[0] && entry.regions.len() == m.regions.len(),
            "incompatible observed function: {}",
            f.name
        );
        for ((expected, hit), r) in entry.regions.iter().zip(&mut entry.hits).zip(m.regions) {
            ensure!(
                expected[..4] == r[..4] && expected[5..] == r[5..],
                "incompatible region coordinates: {}",
                f.name
            );
            *hit |= r[4] > 0;
        }
        entry.seen = true;
    }
    Ok(())
}

fn export(llvm: &Path, elf: &Path, counters: Option<&Path>, format: &str) -> Result<Vec<u8>> {
    let mut cmd = Command::new(llvm.join("llvm-cov"));
    cmd.args(["export", "--fatal-warnings", "-num-threads=1"])
        .arg(format!("-format={format}"))
        .arg("-object")
        .arg(elf);
    if let Some(profile) = counters {
        cmd.arg("-instr-profile").arg(profile);
    } else {
        cmd.arg("--empty-profile");
    }
    let out = cmd.output()?;
    ensure!(
        out.status.success() && out.stderr.is_empty(),
        "object export did not complete cleanly: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    Ok(out.stdout)
}

#[derive(Default)]
struct Group {
    test: bool,
    original: Metrics,
    observed: Metrics,
}
#[derive(Serialize, Default)]
struct Comparison {
    original: Split,
    observed: Split,
}
#[derive(Serialize)]
struct Receipt {
    profile: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    source_commit: Option<String>,
    verified_object_digests: usize,
    scratch_peak_bytes: u64,
    binaries: usize,
    counter_binaries: usize,
    owned_files: usize,
    functions: usize,
    workspace: Comparison,
    crates: BTreeMap<String, Comparison>,
    measured_threshold_failures: Vec<String>,
}
fn total(g: &mut Metrics, regions: &[Region]) -> Result<()> {
    let lines = lines::counts(regions)?;
    g.combine(
        &Metrics {
            lines,
            regions: [
                regions.iter().filter(|r| r[4] > 0).count() as u64,
                regions.len() as u64,
            ],
            ..Default::default()
        },
        u64::max,
    );
    Ok(())
}

fn results(
    root: &Path,
    selection: &Current,
    layout: Layout,
    claims: &BTreeMap<PathBuf, Metrics>,
    original_lines: &LineMap,
    observed_lines: &LineMap,
) -> Result<(BTreeMap<String, Comparison>, Comparison)> {
    ensure!(
        original_lines.keys().eq(observed_lines.keys()) && original_lines.keys().eq(claims.keys()),
        "incomplete LCOV file domain"
    );
    let authored: Vec<_> = claims.keys().map(|p| root.join(p)).collect();
    let scope = Scope::load(root, &authored, &targets(root)?)?;
    let mut groups = BTreeMap::new();
    for (name, mut entry) in layout {
        ensure!(
            entry.seen,
            "no object supplied a reference mapping for {name}"
        );
        let source = root.join(&entry.path);
        let start = entry
            .regions
            .iter()
            .map(|r| [r[0], r[1], r[2], r[3]])
            .min()
            .context("no function coordinates")?;
        let g = groups.entry((entry.path, start)).or_insert_with(|| Group {
            test: true,
            ..Default::default()
        });
        g.test &= entry
            .regions
            .iter()
            .all(|r| scope.test(&source, r[0], r[2]));
        total(&mut g.original, &entry.regions)?;
        for (r, hit) in entry.regions.iter_mut().zip(entry.hits) {
            r[4] = u64::from(hit);
        }
        total(&mut g.observed, &entry.regions)?;
    }
    let mut files: BTreeMap<_, Comparison> = claims
        .keys()
        .cloned()
        .map(|p| (p, Comparison::default()))
        .collect();
    for ((path, _), g) in groups {
        let f = files.get_mut(&path).unwrap();
        f.original.add(&g.original, g.test);
        f.observed.add(&g.observed, g.test);
    }
    let mut crates: BTreeMap<String, Comparison> = BTreeMap::new();
    let mut workspace = Comparison::default();
    for (path, mut f) in files {
        ensure!(
            f.original.registered == claims[&path],
            "could not reproduce original LLVM summary for {}",
            path.display()
        );
        let (before, after) = (&original_lines[&path], &observed_lines[&path]);
        ensure!(
            before.keys().eq(after.keys()),
            "incomplete executable line domain for {}",
            path.display()
        );
        if let Some(changed) = selection.changed.get(&path) {
            for &line in changed {
                if let Some(&hit) = before.get(&line) {
                    let test = scope.test(&root.join(&path), line, line);
                    f.original.add(
                        &Metrics {
                            changed_lines: [u64::from(hit), 1],
                            ..Default::default()
                        },
                        test,
                    );
                    f.observed.add(
                        &Metrics {
                            changed_lines: [u64::from(after[&line]), 1],
                            ..Default::default()
                        },
                        test,
                    );
                }
            }
        }
        let owner = crates.entry(selection.files[&path].clone()).or_default();
        for sum in [&mut *owner, &mut workspace] {
            sum.original.add(&f.original.production, false);
            sum.original
                .add(&f.original.source_identified_test_only, true);
            sum.observed.add(&f.observed.production, false);
            sum.observed
                .add(&f.observed.source_identified_test_only, true);
        }
    }
    Ok((crates, workspace))
}

pub fn run(manifest: &Path, strict: bool) -> Result<()> {
    let input: Manifest = json(manifest)?;
    let source = input.source.canonicalize()?;
    if let Some(sha) = &input.source_commit {
        verify_source(&source, sha)?;
    }
    let selection: Current = json(&input.selection)?;
    ensure!(
        !selection.files.is_empty() && !input.objects.is_empty(),
        "empty object evidence or source selection"
    );
    let libdir = output(Command::new("rustc").args(["--print", "target-libdir"]))?;
    let llvm = Path::new(libdir.trim())
        .parent()
        .context("rustc target libdir")?
        .join("bin");
    let all_ids = build_ids(&llvm, &input.merged_profile)?;
    let scratch = tempfile::tempdir()?;
    let temp = scratch.path();
    let Reference {
        functions: mut layout,
        counts: claims,
        source_names: mut filenames,
    } = raw_layout(&source, &selection, take_map(json(&input.full_json)?)?)?;
    let original_lines = lcov(
        &source,
        &selection,
        BufReader::new(fs::File::open(&input.owned_lcov)?),
    )?;
    let build_sources = custom_build_sources(&source)?;
    let mut observed_lines = LineMap::new();
    let mut observed_ids = BTreeSet::new();
    let mut counter_ids = BTreeSet::new();
    let mut profile_paths = BTreeSet::new();
    let mut merged = Vec::new();
    let objects = input.objects.len();
    let mut scratch_peak = 0;
    let mut verified_digests = 0;
    for (index, item) in input.objects.into_iter().enumerate() {
        let elf = if item.elf.extension().is_some_and(|e| e == "zst") {
            let dest = temp.join("object.elf");
            let file = fs::File::create(&dest)?;
            let success = Command::new("zstd")
                .args(["-qd", "-c", "--"])
                .arg(&item.elf)
                .stdout(file)
                .status()?;
            ensure!(success.success(), "could not unpack {}", item.elf.display());
            dest
        } else {
            item.elf
        };
        if let Some(expected) = item.elf_sha256 {
            check_digest(&elf, &expected)?;
            verified_digests += 1;
        }
        let notes = output(
            Command::new(llvm.join("llvm-readobj"))
                .arg("--notes")
                .arg(&elf),
        )?;
        let ids: Vec<_> = notes
            .lines()
            .filter_map(|l| l.trim().strip_prefix("Build ID: "))
            .collect();
        ensure!(
            ids == [&item.build_id] && observed_ids.insert(item.build_id.clone()),
            "missing, duplicate or different ELF build ID {}",
            item.build_id
        );
        let mut counters = None;
        if !item.profiles.is_empty() {
            for p in &item.profiles {
                ensure!(
                    profile_paths.insert(p.canonicalize()?),
                    "input profile is repeated"
                );
                ensure!(
                    build_ids(&llvm, p)? == BTreeSet::from([item.build_id.clone()]),
                    "counter build ID differs from ELF {}",
                    item.build_id
                );
            }
            let dest = temp.join(format!("module-{index}.profdata"));
            merge(&llvm, temp, &item.profiles, &dest)?;
            ensure!(
                build_ids(&llvm, &dest)? == BTreeSet::from([item.build_id.clone()]),
                "merged counters changed binary identity"
            );
            counter_ids.insert(item.build_id);
            merged.push(dest.clone());
            counters = Some(dest);
        } else {
            ensure!(
                !all_ids.contains(&item.build_id),
                "recorded ELF is missing its counters"
            );
        }
        scratch_peak = scratch_peak.max(scratch_bytes(temp)?);
        let bytes = export(&llvm, &elf, counters.as_deref(), "text")?;
        let doc = take_map(serde_json::from_slice(&bytes)?)?;
        drop(bytes);
        for field in doc.files {
            if let Some(path) = registered_path(&source, &field.filename, &selection)
                && filenames.get(&field.filename) != Some(&path)
            {
                ensure!(
                    build_sources.contains(&path) && claims.contains_key(&path),
                    "unexpected spelling of a selected object source: {}",
                    field.filename
                );
                filenames.insert(field.filename, path);
            }
        }
        if let Some(p) = &counters {
            confirm_executed_symbols(&llvm, p, &doc.functions)?;
        }
        observe(&mut layout, &filenames, &build_sources, doc.functions)?;
        let data = export(&llvm, &elf, counters.as_deref(), "lcov")?;
        for (path, lines) in lcov(&source, &selection, data.as_slice())? {
            let dest = observed_lines.entry(path).or_default();
            for (n, hit) in lines {
                *dest.entry(n).or_default() |= hit;
            }
        }
    }
    ensure!(
        all_ids == counter_ids,
        "complete merged profile contains unaccounted binary IDs"
    );
    let combined = temp.join("reconciled.profdata");
    merge(&llvm, temp, &merged, &combined)?;
    ensure!(
        profile_records(&llvm, &combined)? == profile_records(&llvm, &input.merged_profile)?,
        "per-object counters differ from the complete profile"
    );
    scratch_peak = scratch_peak.max(scratch_bytes(temp)?);
    let functions = layout.len();
    let (crates, workspace) = results(
        &source,
        &selection,
        layout,
        &claims,
        &original_lines,
        &observed_lines,
    )?;
    let mut failures = Vec::new();
    for (name, totals) in crates
        .iter()
        .map(|(n, t)| (n.as_str(), t))
        .chain([("workspace", &workspace)])
    {
        for (method, split) in [
            ("original", &totals.original),
            ("observed", &totals.observed),
        ] {
            failures.extend(failed_metrics(
                &format!("{name} {method} whole file"),
                &split.registered,
            ));
            failures.extend(failed_metrics(
                &format!("{name} {method} production"),
                &split.production,
            ));
        }
    }
    if let Some(sha) = &input.source_commit {
        verify_source(&source, sha)?;
    }
    let receipt = Receipt {
        source_commit: input.source_commit,
        verified_object_digests: verified_digests,
        scratch_peak_bytes: scratch_peak,
        profile: selection.profile,
        binaries: objects,
        counter_binaries: counter_ids.len(),
        owned_files: claims.len(),
        functions,
        workspace,
        crates,
        measured_threshold_failures: failures,
    };
    println!("{}", serde_json::to_string_pretty(&receipt)?);
    if strict {
        ensure!(
            receipt.measured_threshold_failures.is_empty(),
            "{}",
            receipt.measured_threshold_failures.join("\n")
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mapped(name: &str, body_line: u64) -> NamedFunction {
        NamedFunction {
            name: name.into(),
            mapping: Function {
                filenames: vec!["recorded/build.rs".into()],
                regions: vec![[body_line, 1, body_line, 9, 1, 0, 0, 0]],
            },
        }
    }

    #[test]
    fn custom_build_alias_requires_a_complete_existing_source_shape() {
        let path = PathBuf::from("crates/model/build.rs");
        let names = BTreeMap::from([("recorded/build.rs".into(), path.clone())]);
        let mut layout = BTreeMap::from([(
            "test::build".into(),
            Expected {
                path: path.clone(),
                regions: vec![[2, 1, 2, 9, 0, 0, 0, 0]],
                hits: vec![false],
                seen: false,
            },
        )]);
        assert!(
            observe(
                &mut layout,
                &names,
                &BTreeSet::new(),
                vec![mapped("actual::build", 2)]
            )
            .is_err()
        );
        let builds = BTreeSet::from([path]);
        assert!(
            observe(
                &mut layout,
                &names,
                &builds,
                vec![mapped("actual::different", 3)]
            )
            .is_err()
        );
        observe(
            &mut layout,
            &names,
            &builds,
            vec![mapped("actual::build", 2)],
        )
        .unwrap();
        assert_eq!(layout["actual::build"].hits, [true]);
        assert_eq!(layout["test::build"].hits, [false]);
    }
}
