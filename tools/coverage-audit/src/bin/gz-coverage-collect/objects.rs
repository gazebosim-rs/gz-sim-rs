// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::collections::BTreeMap;

#[derive(Serialize)]
pub(super) struct Object {
    build_id: String,
    elf: PathBuf,
    elf_sha256: String,
    profiles: Vec<PathBuf>,
}
#[derive(Serialize)]
pub(super) struct Origin {
    selected: Vec<PathBuf>,
    cargo_artifacts: BTreeMap<PathBuf, FileDigest>,
    map_sha256: String,
    compressed: FileDigest,
}

fn elf_id(llvm: &Path, path: &Path) -> Result<Option<String>> {
    let mut magic = [0; 4];
    if File::open(path)?.read(&mut magic)? != 4 || &magic != b"\x7fELF" {
        return Ok(None);
    }
    let notes = run(Command::new(llvm.join("llvm-readobj"))
        .arg("--notes")
        .arg(path))?;
    let ids: Vec<_> = notes
        .lines()
        .filter_map(|l| l.trim().strip_prefix("Build ID: "))
        .collect();
    ensure!(
        ids.len() <= 1 && ids.iter().all(|x| counters::valid_id(x)),
        "ambiguous or malformed ELF GNU build ID: {}",
        path.display()
    );
    Ok(ids.first().map(|s| s.to_string()))
}

pub(super) fn collect(
    r: &Request,
    modules: &BTreeMap<String, counters::Module>,
    stage: &Path,
    dest: &Path,
    scratch: &Path,
) -> Result<(Vec<Object>, BTreeMap<String, Origin>)> {
    let selection_order = r
        .selected
        .iter()
        .map(|p| regular(p))
        .collect::<Result<Vec<_>>>()?;
    let selected: BTreeSet<_> = selection_order.iter().cloned().collect();
    ensure!(!selected.is_empty(), "no selected coverage objects");
    let candidates = r
        .cargo_filenames
        .iter()
        .map(|p| regular(p))
        .collect::<Result<BTreeSet<_>>>()?;
    ensure!(
        selected.is_subset(&candidates),
        "selected executable is absent from Cargo compiler-artifact filenames"
    );

    let mut inventory = BTreeMap::<String, Vec<PathBuf>>::new();
    let mut selected_ids = BTreeMap::new();
    for path in candidates {
        let id = elf_id(&r.llvm_bin, &path)?;
        if selected.contains(&path) {
            selected_ids.insert(
                path.clone(),
                id.clone().with_context(|| {
                    format!("selected object has no GNU build ID: {}", path.display())
                })?,
            );
        }
        if let Some(id) = id {
            inventory.entry(id).or_default().push(path);
        }
    }
    for id in modules.keys() {
        ensure!(
            inventory.contains_key(id),
            "no Cargo artifact with counter build ID {id}"
        );
    }
    let folder = stage.join("maps");
    fs::create_dir(&folder)?;
    let mut objects = Vec::new();
    let mut origins = BTreeMap::new();
    // Preserve the original export order; append only actually observed Cargo helpers.
    let ids = selection_order
        .iter()
        .map(|p| &selected_ids[p])
        .chain(modules.keys());
    for id in ids {
        let Some(paths) = inventory.remove(id) else {
            continue;
        };
        let path = &paths[0];
        let mut hashes = BTreeMap::new();
        for p in &paths {
            hashes.insert(p.clone(), FileDigest::read(p)?);
        }
        let first = &hashes[path].sha256;
        ensure!(
            hashes.values().all(|v| &v.sha256 == first),
            "different Cargo executables claim build ID {id}: {paths:?}"
        );
        let map = scratch.join("object.elf");
        run(Command::new(r.llvm_bin.join("llvm-objcopy"))
            .args([
                "--strip-all",
                "--only-section=__llvm_covmap",
                "--only-section=__llvm_covfun",
                "--only-section=__llvm_prf_names",
                "--only-section=.note.gnu.build-id",
            ])
            .arg(path)
            .arg(&map))?;
        ensure!(
            elf_id(&r.llvm_bin, &map)?.as_deref() == Some(id.as_str()),
            "extracted ELF build ID mismatch for {id}"
        );
        let sections = run(Command::new(r.llvm_bin.join("llvm-readobj"))
            .arg("--sections")
            .arg(&map))?;
        let sections: BTreeSet<_> = sections
            .lines()
            .filter_map(|l| l.trim().strip_prefix("Name: ")?.split_whitespace().next())
            .collect();
        ensure!(
            ["__llvm_covmap", "__llvm_covfun", "__llvm_prf_names"]
                .iter()
                .all(|s| sections.contains(s)),
            "incomplete coverage sections in Cargo object {id}"
        );
        let map_hash = FileDigest::read(&map)?.sha256;
        let rel = Path::new("maps").join(format!("{id}.covmap.zst"));
        let compressed = stage.join(&rel);
        run(Command::new("zstd")
            .args(["-q", "-3", "-T1", "-c", "--"])
            .arg(&map)
            .stdout(File::create(&compressed)?))?;
        fs::remove_file(&map)?;
        for (p, v) in &hashes {
            v.check(p)?;
        }
        let profiles = modules
            .get(id)
            .map(|m| dest.join(&m.profile))
            .into_iter()
            .collect();
        objects.push(Object {
            build_id: id.clone(),
            elf: dest.join(&rel),
            elf_sha256: map_hash.clone(),
            profiles,
        });
        origins.insert(
            id.clone(),
            Origin {
                selected: paths.into_iter().filter(|p| selected.contains(p)).collect(),
                cargo_artifacts: hashes,
                map_sha256: map_hash,
                compressed: FileDigest::read(&compressed)?,
            },
        );
    }
    Ok((objects, origins))
}
