// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
mod lines;
mod object_evidence;
mod scope;

use anyhow::{Context, Result, bail, ensure};
use lines::Region;
use scope::Scope;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::{
    collections::{BTreeMap, BTreeSet},
    env, fs,
    path::{Component, Path, PathBuf},
    process::Command,
};

fn json<T: DeserializeOwned>(path: &Path) -> Result<T> {
    serde_json::from_slice(&fs::read(path)?).with_context(|| path.display().to_string())
}
fn output(cmd: &mut Command) -> Result<String> {
    let out = cmd.output()?;
    ensure!(
        out.status.success(),
        "{cmd:?}: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    Ok(String::from_utf8(out.stdout)?)
}

#[derive(Deserialize)]
struct Export<T> {
    data: Vec<T>,
}
#[derive(Deserialize)]
struct Owned {
    files: Vec<Source>,
}
#[derive(Deserialize)]
struct Source {
    filename: String,
    summary: FileTotals,
}
#[derive(Deserialize)]
struct FileTotals {
    regions: Tally,
    lines: Tally,
}
#[derive(Deserialize)]
struct Tally {
    covered: u64,
    count: u64,
}
#[derive(Deserialize)]
struct Full {
    functions: Vec<Function>,
}
#[derive(Deserialize)]
struct Function {
    filenames: Vec<String>,
    regions: Vec<Region>,
}
#[derive(Deserialize)]
struct Metadata {
    packages: Vec<Package>,
}
#[derive(Deserialize)]
struct Package {
    targets: Vec<Target>,
}
#[derive(Deserialize)]
struct Target {
    kind: Vec<String>,
    src_path: PathBuf,
}
#[derive(Deserialize, Serialize, Default, Debug, PartialEq, Eq, Clone, Copy)]
struct Metrics {
    regions: [u64; 2],
    lines: [u64; 2],
    changed_lines: [u64; 2],
}
impl Metrics {
    fn combine(&mut self, other: &Self, op: fn(u64, u64) -> u64) {
        for (a, b) in [
            (&mut self.regions, other.regions),
            (&mut self.lines, other.lines),
            (&mut self.changed_lines, other.changed_lines),
        ] {
            for (slot, v) in a.iter_mut().zip(b) {
                *slot = op(*slot, v);
            }
        }
    }
    fn add(&mut self, other: &Self) {
        self.combine(other, |a, b| a + b)
    }
}
#[derive(Deserialize)]
struct Profile {
    crates: BTreeMap<String, Metrics>,
    workspace: Metrics,
}
#[derive(Serialize, Default)]
struct Split {
    production: Metrics,
    source_identified_test_only: Metrics,
    registered: Metrics,
}
impl Split {
    fn add(&mut self, m: &Metrics, test: bool) {
        self.registered.add(m);
        if test {
            self.source_identified_test_only.add(m)
        } else {
            self.production.add(m)
        }
    }
}
#[derive(Serialize)]
struct Report {
    #[serde(skip_serializing_if = "Option::is_none")]
    source_commit: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    comparison_base: Option<String>,
    profile: String,
    checked_owned_files: usize,
    workspace: Split,
    crates: BTreeMap<String, Split>,
    /// Coordinates are unioned across generic instantiations, independently of LLVM's maximum counts.
    never_hit_production_regions_by_file: BTreeMap<PathBuf, usize>,
}
struct FileAudit {
    package: String,
    relative: PathBuf,
    source: PathBuf,
    expected: Metrics,
    actual: Metrics,
    functions: BTreeMap<[u64; 4], Group>,
}
struct Group {
    test: bool,
    metrics: Metrics,
    positions: BTreeMap<[u64; 4], bool>,
}
impl Group {
    fn merge(&mut self, test: bool, metrics: &Metrics, regions: &[Region]) {
        self.test &= test;
        self.metrics.combine(metrics, u64::max);
        for r in regions {
            *self.positions.entry([r[0], r[1], r[2], r[3]]).or_default() |= r[4] > 0;
        }
    }
}
fn relative(name: &str) -> Result<PathBuf> {
    let suffix = name
        .strip_prefix("crates/")
        .or_else(|| name.rsplit_once("/crates/").map(|(_, s)| s))
        .context("expected a crate source path")?;
    let mut normalized = PathBuf::new();
    for component in Path::new(suffix).components() {
        match component {
            Component::Normal(part) => normalized.push(part),
            Component::CurDir => (),
            Component::ParentDir if normalized.components().count() > 1 => {
                normalized.pop();
            }
            _ => bail!("unexpected owned path {name}"),
        }
    }
    ensure!(
        normalized.extension().is_some_and(|e| e == "rs"),
        "expected Rust source {name}"
    );
    Ok(Path::new("crates").join(normalized))
}
fn targets(repo: &Path) -> Result<Vec<PathBuf>> {
    let md: Metadata =
        serde_json::from_str(&output(Command::new("cargo").current_dir(repo).args([
            "metadata",
            "--locked",
            "--no-deps",
            "--format-version=1",
        ]))?)?;
    let mut roots = Vec::new();
    for pkg in md.packages {
        for target in pkg.targets {
            if target.kind.iter().any(|k| {
                matches!(
                    k.as_str(),
                    "lib" | "bin" | "rlib" | "cdylib" | "staticlib" | "proc-macro" | "custom-build"
                )
            }) {
                roots.push(target.src_path.canonicalize()?);
            }
        }
    }
    ensure!(
        !roots.is_empty(),
        "workspace contains no matching production targets"
    );
    Ok(roots)
}
fn changed_hunks(diff: &str) -> Result<Vec<std::ops::Range<u64>>> {
    diff.lines()
        .filter(|l| l.starts_with("@@ "))
        .map(|l| {
            let new = l
                .split_ascii_whitespace()
                .nth(2)
                .and_then(|s| s.strip_prefix('+'))
                .context("bad Git hunk")?;
            let (start, count) = new.split_once(',').unwrap_or((new, "1"));
            let start: u64 = start.parse()?;
            let count: u64 = count.parse()?;
            Ok(start..start.checked_add(count).context("hunk range overflow")?)
        })
        .collect()
}
fn changed(repo: &Path, base: &str, head: &str, file: &Path) -> Result<Vec<std::ops::Range<u64>>> {
    if base == "0".repeat(40) {
        return Ok(std::iter::once(1..u64::MAX).collect());
    }
    let diff = output(
        Command::new("git")
            .current_dir(repo)
            .args([
                "diff",
                "--no-ext-diff",
                "--no-textconv",
                "--no-color",
                "--no-renames",
                "--unified=0",
                base,
                head,
                "--",
            ])
            .arg(file),
    )?;
    changed_hunks(&diff)
}

fn audit(args: &[String]) -> Result<Report> {
    let [repo, profile, full, owned, lcov, summary] = args else {
        bail!(
            "usage: gz-production-coverage-audit [--check] SOURCE PROFILE FULL_JSON OWNED_JSON OWNED_LCOV SUMMARY_JSON"
        )
    };
    let repo = Path::new(repo).canonicalize()?;
    let meta: serde_json::Value = json(Path::new(summary))?;
    let head = meta["source_commit"]
        .as_str()
        .context("summary needs source_commit")?;
    let base = meta["comparison_base"]
        .as_str()
        .context("summary needs comparison_base")?;
    for sha in [head, base] {
        ensure!(
            sha.len() == 40 && sha.bytes().all(|c| c.is_ascii_hexdigit()),
            "expected full git hashes"
        );
    }
    ensure!(
        output(
            Command::new("git")
                .current_dir(&repo)
                .args(["rev-parse", "HEAD"])
        )?
        .trim()
            == head,
        "checkout and summary commit differ"
    );
    let dirty = output(Command::new("git").current_dir(&repo).args([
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
        "audited workspace sources differ from checkout: {dirty}"
    );
    let reference: Profile = if let Some(p) = meta.get("profiles") {
        serde_json::from_value(p[profile].clone())?
    } else {
        ensure!(
            meta["profile"] == profile.as_str(),
            "summary profile differs"
        );
        serde_json::from_value(meta.clone())?
    };
    measure(
        &repo,
        profile,
        full,
        owned,
        lcov,
        Input::Archive {
            head,
            base,
            reference,
        },
    )
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Current {
    profile: String,
    files: BTreeMap<PathBuf, String>,
    changed: BTreeMap<PathBuf, BTreeSet<u64>>,
}

enum Input<'a> {
    Archive {
        head: &'a str,
        base: &'a str,
        reference: Profile,
    },
    Current(Current),
}

fn audit_current(args: &[String]) -> Result<Report> {
    let [repo, profile, full, owned, lcov, selection] = args else {
        bail!("expected SOURCE PROFILE FULL_JSON OWNED_JSON OWNED_LCOV SELECTION_JSON")
    };
    let repo = Path::new(repo).canonicalize()?;
    let current: Current = json(Path::new(selection))?;
    ensure!(
        current.profile == *profile && !current.files.is_empty(),
        "invalid profile selection"
    );
    measure(&repo, profile, full, owned, lcov, Input::Current(current))
}

fn measure(
    repo: &Path,
    profile: &str,
    full: &str,
    owned: &str,
    lcov: &str,
    input: Input<'_>,
) -> Result<Report> {
    let owned: Export<Owned> = json(Path::new(owned))?;
    let [owned]: [Owned; 1] = owned
        .data
        .try_into()
        .ok()
        .context("expected one owned export")?;
    let mut files = BTreeMap::new();
    let mut source_paths = BTreeSet::new();
    for row in owned.files {
        let (rel, package) = match &input {
            Input::Archive { reference, .. } => {
                let rel = relative(&row.filename)?;
                let package = rel
                    .components()
                    .nth(1)
                    .context("missing crate")?
                    .as_os_str()
                    .to_str()
                    .context("non-UTF8 path")?
                    .to_owned();
                ensure!(
                    reference.crates.contains_key(&package),
                    "unexpected crate {package}"
                );
                (rel, package)
            }
            Input::Current(selection) => {
                // The live Cargo plan owns targets, including targets whose
                // package name differs from their directory name.
                let local = Path::new(&row.filename)
                    .canonicalize()
                    .ok()
                    .and_then(|p| p.strip_prefix(repo).ok().map(Path::to_path_buf));
                let rel = match local {
                    Some(path) => path,
                    None => relative(&row.filename)?,
                };
                let package = selection
                    .files
                    .get(&rel)
                    .with_context(|| format!("unexpected owned file {}", rel.display()))?
                    .clone();
                (rel, package)
            }
        };
        let source = repo.join(&rel).canonicalize()?;
        ensure!(
            source == repo.join(&rel) && source_paths.insert(source.clone()),
            "aliased or duplicate owned source {}",
            rel.display()
        );
        let expected = Metrics {
            regions: [row.summary.regions.covered, row.summary.regions.count],
            lines: [row.summary.lines.covered, row.summary.lines.count],
            ..Default::default()
        };
        files.insert(
            row.filename,
            FileAudit {
                package,
                relative: rel,
                source,
                expected,
                actual: Metrics::default(),
                functions: Default::default(),
            },
        );
    }
    if let Input::Current(selection) = &input {
        ensure!(
            files.len() == selection.files.len(),
            "missing required owned file in LLVM export"
        );
    }
    let scope = Scope::load(
        repo,
        &source_paths.into_iter().collect::<Vec<_>>(),
        &targets(repo)?,
    )?;
    let full: Export<Full> = json(Path::new(full))?;
    let [full]: [Full; 1] = full
        .data
        .try_into()
        .ok()
        .context("expected one full export")?;
    for function in full.functions {
        let Some((name, _)) = function.filenames.split_first() else {
            bail!("function missing filenames")
        };
        let Some(file) = files.get_mut(name) else {
            ensure!(
                !function.filenames.iter().any(|n| files.contains_key(n)),
                "unexpected expansion into an owned source"
            );
            continue;
        };
        ensure!(
            function.filenames.len() == 1 && !function.regions.is_empty(),
            "unsupported LLVM function in {name}"
        );
        let key = function
            .regions
            .iter()
            .map(|r| [r[0], r[1], r[2], r[3]])
            .min()
            .unwrap();
        let test = function
            .regions
            .iter()
            .all(|r| scope.test(&file.source, r[0], r[2]));
        let m = Metrics {
            regions: [
                function.regions.iter().filter(|r| r[4] > 0).count() as u64,
                function.regions.len() as u64,
            ],
            lines: lines::counts(&function.regions)?,
            ..Default::default()
        };
        file.functions
            .entry(key)
            .or_insert_with(|| Group {
                test: true,
                metrics: Metrics::default(),
                positions: Default::default(),
            })
            .merge(test, &m, &function.regions);
    }
    let mut crates = BTreeMap::new();
    let mut ranking = BTreeMap::new();
    for file in files.values_mut() {
        let split: &mut Split = crates.entry(file.package.clone()).or_default();
        let mut missing = 0;
        for g in file.functions.values() {
            split.add(&g.metrics, g.test);
            file.actual.add(&g.metrics);
            if !g.test {
                missing += g.positions.values().filter(|h| !**h).count()
            }
        }
        if missing > 0 {
            ranking.insert(file.relative.clone(), missing);
        }
        ensure!(
            file.actual == file.expected,
            "LLVM reconstruction mismatch in {}: {:?} vs {:?}",
            file.relative.display(),
            file.actual,
            file.expected
        );
    }
    let mut source = None;
    let mut sections = BTreeSet::new();
    let mut recorded = BTreeSet::new();
    let mut ranges = Vec::new();
    for line in fs::read_to_string(lcov)?.lines() {
        if let Some(name) = line.strip_prefix("SF:") {
            ensure!(
                source.is_none() && sections.insert(name.to_owned()),
                "duplicate or unclosed LCOV source"
            );
            let f = files
                .get(name)
                .context("LCOV source absent from owned export")?;
            if let Input::Archive { base, head, .. } = &input {
                ranges = changed(repo, base, head, &f.relative)?;
            }
            source = Some(f);
            recorded.clear();
        } else if let Some(data) = line.strip_prefix("DA:") {
            let f = source.context("LCOV count outside source")?;
            let mut fields = data.split(',');
            let n: u64 = fields.next().unwrap().parse()?;
            let hits: u64 = fields.next().context("LCOV count missing")?.parse()?;
            ensure!(
                n > 0 && recorded.insert(n),
                "duplicate or invalid LCOV line"
            );
            let selected = match &input {
                Input::Archive { .. } => ranges.iter().any(|r| r.contains(&n)),
                Input::Current(selection) => selection
                    .changed
                    .get(&f.relative)
                    .is_some_and(|lines| lines.contains(&n)),
            };
            if selected {
                crates.get_mut(&f.package).unwrap().add(
                    &Metrics {
                        changed_lines: [u64::from(hits > 0), 1],
                        ..Default::default()
                    },
                    scope.test(&f.source, n, n),
                );
            }
        } else if line == "end_of_record" {
            ensure!(source.take().is_some(), "unexpected LCOV record end");
        }
    }
    ensure!(
        source.is_none() && sections.len() == files.len(),
        "incomplete owned LCOV"
    );
    let mut workspace = Split::default();
    for split in crates.values() {
        workspace.add(&split.production, false);
        workspace.add(&split.source_identified_test_only, true);
    }
    let (source_commit, comparison_base) = match input {
        Input::Archive {
            head,
            base,
            reference,
        } => {
            ensure!(
                reference.crates.len() == crates.len(),
                "registered crate set differs"
            );
            for (name, split) in &crates {
                ensure!(
                    reference.crates.get(name) == Some(&split.registered),
                    "registered metrics differ for {name}: {:?}",
                    split.registered
                );
            }
            ensure!(
                workspace.registered == reference.workspace,
                "registered workspace metrics differ"
            );
            (Some(head.to_owned()), Some(base.to_owned()))
        }
        Input::Current(_) => (None, None),
    };
    Ok(Report {
        source_commit,
        comparison_base,
        profile: profile.to_owned(),
        checked_owned_files: files.len(),
        workspace,
        crates,
        never_hit_production_regions_by_file: ranking,
    })
}
/// The release policy permits a crate with no executable lines in the diff.
fn failed_metrics(scope: &str, m: &Metrics) -> Vec<String> {
    let mut failures = Vec::new();
    for (metric, [covered, count]) in [
        ("lines", m.lines),
        ("regions", m.regions),
        ("changed lines", m.changed_lines),
    ] {
        if count == 0 && metric == "changed lines" {
            continue;
        }
        if u128::from(covered) * 100 <= u128::from(count) * 95 {
            failures.push(format!(
                "{scope} {metric} {covered}/{count} must exceed 95%"
            ));
        }
    }
    failures
}

fn main() -> Result<()> {
    let mut args = env::args().skip(1).peekable();
    let check = args.next_if(|arg| arg == "--check").is_some();
    if args.next_if(|arg| arg == "--object-evidence").is_some() {
        let [manifest] = args
            .collect::<Vec<_>>()
            .try_into()
            .map_err(|_: Vec<String>| anyhow::anyhow!("expected one object-evidence manifest"))?;
        return object_evidence::run(Path::new(&manifest), check);
    }
    let current = args.next_if(|arg| arg == "--current").is_some();
    let args = args.collect::<Vec<_>>();
    let report = if current {
        audit_current(&args)?
    } else {
        audit(&args)?
    };
    println!("{}", serde_json::to_string_pretty(&report)?);
    if check {
        let mut failures = failed_metrics("workspace", &report.workspace.production);
        for (name, split) in &report.crates {
            failures.extend(failed_metrics(name, &split.production));
        }
        ensure!(failures.is_empty(), "{}", failures.join("\n"));
    }
    Ok(())
}

#[cfg(test)]
mod tests;
