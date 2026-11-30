// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::collections::BTreeMap;

pub(super) fn ids(llvm: &Path, profile: &Path) -> Result<BTreeSet<String>> {
    let text = run(Command::new(llvm.join("llvm-profdata"))
        .args(["show", "--binary-ids"])
        .arg(profile))?;
    let (_, ids) = text
        .split_once("Binary IDs:")
        .context("profile has no binary IDs")?;
    let ids: BTreeSet<_> = ids.split_ascii_whitespace().map(str::to_owned).collect();
    ensure!(
        !ids.is_empty() && ids.iter().all(|s| valid_id(s)),
        "invalid or missing binary ID: {}",
        profile.display()
    );
    Ok(ids)
}

pub(super) fn valid_id(s: &str) -> bool {
    !s.is_empty()
        && s.len().is_multiple_of(2)
        && s.bytes()
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
}

#[derive(Serialize)]
pub(super) struct Module {
    pub(super) profile: PathBuf,
    profile_digest: FileDigest,
    raw: BTreeMap<PathBuf, FileDigest>,
}

struct Raw {
    path: PathBuf,
    digest: FileDigest,
}

fn signature(path: &Path) -> Result<Option<String>> {
    // For the pinned LLVM 64-bit raw v10 format, word 2 gives the size of its
    // binary-ID section. An ID-less file must not disappear into a group's union.
    // Other layouts are read individually by LLVM rather than guessed.
    let mut header = [0u8; 24];
    File::open(path)?
        .read_exact(&mut header)
        .with_context(|| format!("truncated raw header: {}", path.display()))?;
    let little = match &header[..8] {
        b"\x81rforpl\xff" | b"\x81Rforpl\xff" => true,
        b"\xfflprofr\x81" | b"\xfflprofR\x81" => false,
        _ => anyhow::bail!("expected raw LLVM counters: {}", path.display()),
    };
    let word = |bytes: [u8; 8]| {
        if little {
            u64::from_le_bytes(bytes)
        } else {
            u64::from_be_bytes(bytes)
        }
    };
    if word(header[8..16].try_into()?) & 0xffff_ffff != 10 {
        return Ok(None);
    }
    ensure!(
        word(header[16..24].try_into()?) > 0,
        "raw profile lacks a binary ID: {}",
        path.display()
    );
    let stem = path
        .file_stem()
        .and_then(|v| v.to_str())
        .context("invalid raw filename")?;
    let name = stem.rsplit('-').next().unwrap_or(stem);
    Ok(name
        .split_once('_')
        .filter(|(module, slot)| module.parse::<u64>().is_ok() && slot.parse::<u32>().is_ok())
        .map(|(module, _)| module.to_owned()))
}

fn merge<'a>(
    llvm: &Path,
    inputs: impl Iterator<Item = &'a Path>,
    scratch: &Path,
    dest: &Path,
) -> Result<()> {
    let list = scratch.join("input-files.txt");
    let mut paths = io::BufWriter::new(File::create(&list)?);
    for p in inputs {
        let s = p.to_str().context("non-UTF8 profile filename")?;
        ensure!(
            !s.contains(['\r', '\n']),
            "raw filename cannot be represented by LLVM"
        );
        writeln!(paths, "{s}")?;
    }
    paths.flush()?;
    run(Command::new(llvm.join("llvm-profdata"))
        .args(["merge", "--failure-mode=any", "-sparse"])
        .arg(format!("--input-files={}", list.display()))
        .arg("-o")
        .arg(dest))?;
    Ok(())
}

pub(super) fn collect(
    r: &Request,
    stage: &Path,
    scratch: &Path,
) -> Result<BTreeMap<String, Module>> {
    let input_list = fs::read_to_string(&r.raw_inputs)?;
    let mut groups = BTreeMap::<String, Vec<Raw>>::new();
    let mut unique = BTreeSet::new();
    for (i, line) in input_list.lines().enumerate() {
        let path = regular(Path::new(line))?;
        let digest = FileDigest::read(&path)?;
        ensure!(
            unique.insert((digest.stamp.device, digest.stamp.inode)),
            "duplicate raw input: {}",
            path.display()
        );
        let sig = signature(&path)?.unwrap_or_else(|| format!("individual-{i}"));
        groups.entry(sig).or_default().push(Raw { path, digest });
    }
    ensure!(!groups.is_empty(), "raw input list is empty");

    let mut attributed = BTreeMap::<String, Vec<(PathBuf, Vec<Raw>)>>::new();
    for (i, (_, raws)) in groups.into_iter().enumerate() {
        let data = scratch.join(format!("group-{i}.profdata"));
        let found = merge(
            &r.llvm_bin,
            raws.iter().map(|v| v.path.as_path()),
            scratch,
            &data,
        )
        .and_then(|()| ids(&r.llvm_bin, &data));
        match found {
            Ok(ids) if ids.len() == 1 => {
                let id = ids.into_iter().next().unwrap();
                attributed.entry(id).or_default().push((data, raws));
                continue;
            }
            Err(error) if raws.len() == 1 => return Err(error),
            _ => {}
        }
        // %m is only a batching hint. A signature collision can have multiple
        // IDs, or incompatible counters that LLVM cannot merge as one group.
        if data.exists() {
            fs::remove_file(data)?;
        }
        for raw in raws {
            let individual = ids(&r.llvm_bin, &raw.path)?;
            ensure!(
                individual.len() == 1,
                "ambiguous build IDs in one raw input: {}",
                raw.path.display()
            );
            let id = individual.into_iter().next().unwrap();
            attributed
                .entry(id)
                .or_default()
                .push((raw.path.clone(), vec![raw]));
        }
    }
    let folder = stage.join("profiles");
    fs::create_dir(&folder)?;
    let mut modules = BTreeMap::new();
    for (id, groups) in attributed {
        let rel = Path::new("profiles").join(format!("{id}.profdata"));
        let dest = stage.join(&rel);
        if let [(file, _)] = groups.as_slice()
            && file.parent() == Some(scratch)
        {
            fs::rename(file, &dest)?;
        } else {
            merge(
                &r.llvm_bin,
                groups.iter().map(|(p, _)| p.as_path()),
                scratch,
                &dest,
            )?;
            for (file, _) in &groups {
                if file.parent() == Some(scratch) {
                    fs::remove_file(file)?;
                }
            }
        }
        ensure!(
            ids(&r.llvm_bin, &dest)? == BTreeSet::from([id.clone()]),
            "merged module ID mismatch for {id}"
        );
        let mut raw = BTreeMap::new();
        for v in groups.into_iter().flat_map(|(_, r)| r) {
            v.digest.check(&v.path)?;
            raw.insert(v.path, v.digest);
        }
        modules.insert(
            id,
            Module {
                profile: rel,
                profile_digest: FileDigest::read(&dest)?,
                raw,
            },
        );
    }
    Ok(modules)
}
