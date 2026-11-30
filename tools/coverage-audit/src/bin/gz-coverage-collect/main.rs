// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Retain build-ID-bound Linux coverage evidence. Only inspect the Cargo artifacts.
mod counters;
mod objects;

use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeSet,
    fs::{self, File, Metadata},
    io::{self, BufReader, Read, Write},
    path::{Path, PathBuf},
    process::Command,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Request {
    llvm_bin: PathBuf,
    selected: Vec<PathBuf>,
    cargo_filenames: Vec<PathBuf>,
    raw_inputs: PathBuf,
    source: PathBuf,
    source_commit: Option<String>,
    selection: PathBuf,
    full_json: PathBuf,
    owned_lcov: PathBuf,
    merged_profile: PathBuf,
}

#[derive(Serialize)]
struct Manifest<'a> {
    source: &'a Path,
    #[serde(skip_serializing_if = "Option::is_none")]
    source_commit: Option<&'a str>,
    selection: &'a Path,
    full_json: &'a Path,
    owned_lcov: &'a Path,
    merged_profile: &'a Path,
    objects: Vec<objects::Object>,
}

fn run(command: &mut Command) -> Result<String> {
    let output = command.output().with_context(|| format!("{command:?}"))?;
    ensure!(
        output.status.success() && output.stderr.is_empty(),
        "{command:?}: {} {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    Ok(String::from_utf8(output.stdout)?)
}

// Detect replacement or in-place mutation while a file is being hashed or used by LLVM.
#[derive(Debug, PartialEq, Eq)]
struct Stamp {
    device: u64,
    inode: u64,
    bytes: u64,
    modified: (i64, i64),
    changed: (i64, i64),
}
impl Stamp {
    #[cfg(unix)]
    fn new(m: Metadata) -> Result<Self> {
        use std::os::unix::fs::MetadataExt;
        ensure!(m.is_file(), "input is not a regular file");
        Ok(Self {
            device: m.dev(),
            inode: m.ino(),
            bytes: m.len(),
            modified: (m.mtime(), m.mtime_nsec()),
            changed: (m.ctime(), m.ctime_nsec()),
        })
    }
    #[cfg(not(unix))]
    fn new(_: Metadata) -> Result<Self> {
        anyhow::bail!("Linux ELF coverage collection needs Unix file identity")
    }
}

#[derive(Serialize)]
struct FileDigest {
    bytes: u64,
    sha256: String,
    #[serde(skip)]
    stamp: Stamp,
}
impl FileDigest {
    fn read(path: &Path) -> Result<Self> {
        let file = File::open(path).with_context(|| path.display().to_string())?;
        let stamp = Stamp::new(file.metadata()?)?;
        let mut digest = Sha256::new();
        let bytes = io::copy(&mut BufReader::new(file), &mut digest)?;
        let value = Self {
            bytes,
            sha256: format!("{:x}", digest.finalize()),
            stamp,
        };
        value.check(path)?;
        Ok(value)
    }
    fn check(&self, path: &Path) -> Result<()> {
        ensure!(
            self.stamp == Stamp::new(fs::metadata(path)?)? && self.bytes == self.stamp.bytes,
            "input changed during collection: {}",
            path.display()
        );
        Ok(())
    }
}

fn regular(path: &Path) -> Result<PathBuf> {
    ensure!(
        path.is_absolute() && path.is_file(),
        "missing or non-absolute input: {}",
        path.display()
    );
    Ok(path.canonicalize()?)
}

fn json_file(path: &Path, value: &impl Serialize) -> Result<()> {
    let mut file = io::BufWriter::new(File::create(path)?);
    serde_json::to_writer(&mut file, value)?;
    file.write_all(b"\n")?;
    file.flush()?;
    Ok(())
}

fn collect(input: &Path, output: &Path) -> Result<()> {
    let request_bytes = fs::read(input)?;
    let r: Request = serde_json::from_slice(&request_bytes)?;
    ensure!(
        r.source.is_absolute() && r.source.is_dir() && r.llvm_bin.is_absolute(),
        "absolute source and LLVM directories required"
    );
    for path in [
        &r.selection,
        &r.full_json,
        &r.owned_lcov,
        &r.merged_profile,
        &r.raw_inputs,
    ] {
        regular(path)?;
    }
    if let Some(sha) = &r.source_commit {
        let head = run(Command::new("git").arg("-C").arg(&r.source).args([
            "rev-parse",
            "--verify",
            "HEAD",
        ]))?;
        ensure!(
            sha.len() == 40 && head.trim() == sha,
            "source commit differs from the requested build"
        );
    }
    ensure!(
        !output.try_exists()?,
        "output already exists: {}",
        output.display()
    );
    let parent = output
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let dest = parent
        .canonicalize()?
        .join(output.file_name().context("invalid output directory")?);
    let staging = tempfile::Builder::new()
        .prefix(".collect-")
        .tempdir_in(parent)?;
    let scratch = tempfile::tempdir_in(staging.path())?;
    let raw_manifest = FileDigest::read(&r.raw_inputs)?;
    let merged_profile = FileDigest::read(&r.merged_profile)?;
    let sources = counters::collect(&r, staging.path(), scratch.path())?;
    let global = counters::ids(&r.llvm_bin, &r.merged_profile)?;
    ensure!(
        global == sources.keys().cloned().collect::<BTreeSet<_>>(),
        "raw modules disagree with the complete merged profile"
    );
    let (objects, origins) = objects::collect(&r, &sources, staging.path(), &dest, scratch.path())?;
    drop(scratch);
    let manifest = Manifest {
        source: &r.source,
        source_commit: r.source_commit.as_deref(),
        selection: &r.selection,
        full_json: &r.full_json,
        owned_lcov: &r.owned_lcov,
        merged_profile: &r.merged_profile,
        objects,
    };
    json_file(&staging.path().join("manifest.json"), &manifest)?;
    raw_manifest.check(&r.raw_inputs)?;
    merged_profile.check(&r.merged_profile)?;
    json_file(
        &staging.path().join("provenance.json"),
        &serde_json::json!({
            "request_sha256":format!("{:x}", Sha256::digest(&request_bytes)),
            "raw_input_list": r.raw_inputs,
            "raw_manifest": raw_manifest,
            "merged_profile": merged_profile,
            "objects":origins, "modules":sources
        }),
    )?;
    // Reserve this name without replacing another writer, then expose the complete tree.
    fs::create_dir(&dest)?;
    if let Err(err) = fs::rename(staging.path(), &dest) {
        fs::remove_dir(&dest)?;
        return Err(err.into());
    }
    Ok(())
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let [request, dest] = args.as_slice() else {
        anyhow::bail!("usage: gz-coverage-collect REQUEST.json NEW_OUTPUT_DIRECTORY");
    };
    collect(Path::new(request), Path::new(dest))
}
