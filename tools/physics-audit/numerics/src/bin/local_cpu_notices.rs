// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bind the installed artifacts' Cargo package IDs to redistribution notices.
use serde_json::{Value, json};
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
    fs,
    path::{Path, PathBuf},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn json_file(path: &Path) -> Result<Value> {
    Ok(serde_json::from_slice(&fs::read(path)?)?)
}

fn list<'a>(doc: &'a Value, field: &str) -> Result<&'a Vec<Value>> {
    doc[field]
        .as_array()
        .ok_or_else(|| format!("missing array {field}").into())
}

fn field<'a>(doc: &'a Value, key: &str) -> Result<&'a str> {
    doc[key]
        .as_str()
        .ok_or_else(|| format!("missing string {key}").into())
}

fn compiled(path: &Path) -> Result<BTreeSet<String>> {
    let mut ids = BTreeSet::new();
    let mut complete = false;
    for line in fs::read_to_string(path)?.lines() {
        let row: Value = serde_json::from_str(line)?;
        match row["reason"].as_str() {
            Some("compiler-artifact") => {
                ids.insert(field(&row, "package_id")?.to_owned());
            }
            Some("build-finished") => {
                complete = row["success"] == true;
            }
            _ => {}
        }
    }
    if ids.is_empty() || !complete {
        return Err(format!("incomplete Cargo build in {}", path.display()).into());
    }
    Ok(ids)
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).map(PathBuf::from).collect();
    let [package, sim_meta, audit_meta, cli, scene, smoke] = args.as_slice() else {
        return Err("usage: local_cpu_notices PACKAGE SIM_METADATA AUDIT_METADATA CLI_BUILD SCENE_BUILD SMOKE_BUILD".into());
    };
    let port = json_file(&package.join("notices.json"))?;
    let mut notices = BTreeMap::new();
    for row in list(&port, "packages")? {
        notices.insert(field(row, "id")?, row);
    }
    let mut inventory = BTreeMap::new();
    let mut targets = BTreeMap::new();
    let sim = json_file(sim_meta)?;
    let audit = json_file(audit_meta)?;
    let workspace = Path::new(field(&sim, "workspace_root")?);
    for (name, log, meta) in [
        ("cli", cli, &sim),
        ("scene", scene, &sim),
        ("smoke", smoke, &audit),
    ] {
        let mut graph = BTreeSet::new();
        for id in compiled(log)? {
            let row = list(meta, "packages")?
                .iter()
                .find(|p| p["id"] == id)
                .ok_or_else(|| format!("missing Cargo metadata for {id}"))?;
            let crate_name = field(row, "name")?;
            let version = field(row, "version")?;
            let manifest = Path::new(field(row, "manifest_path")?);
            let (key, texts) = if row["source"].is_null() {
                let rel = manifest.strip_prefix(workspace)?;
                (
                    format!("{}#{crate_name}@{version}", rel.display()),
                    vec!["LICENSE".to_owned(), "NOTICE".to_owned()],
                )
            } else if let Some(prior) = notices.get(id.as_str()) {
                if row["source"] != prior["source"] || row["license"] != prior["license"] {
                    return Err(format!("source or license metadata changed for {id}").into());
                }
                let files = list(prior, "texts")?
                    .iter()
                    .map(|p| {
                        p.as_str()
                            .map(|s| format!("notices/{s}"))
                            .ok_or("invalid notice path")
                    })
                    .collect::<std::result::Result<Vec<_>, _>>()?;
                (id, files)
            } else if row["source"] == "registry+https://github.com/rust-lang/crates.io-index" {
                let names: &[&str] = match field(row, "license")? {
                    "MIT"
                        if !manifest.with_file_name("LICENSE").is_file()
                            && manifest.with_file_name("LICENSE.md").is_file() =>
                    {
                        &["LICENSE.md"]
                    }
                    "MIT" => &["LICENSE"],
                    "MIT OR Apache-2.0" | "Apache-2.0 OR MIT" => &["LICENSE-MIT", "LICENSE-APACHE"],
                    other => {
                        return Err(format!("missing notice binding for {id} ({other})").into());
                    }
                };
                let mut files = Vec::new();
                for name in names.iter().copied().chain(
                    ["NOTICE", "COPYRIGHT"]
                        .into_iter()
                        .filter(|n| manifest.with_file_name(n).is_file()),
                ) {
                    let relative = format!("notices/{crate_name}-{version}-{name}");
                    let path = manifest.with_file_name(name);
                    let text = fs::read(&path)
                        .map_err(|error| format!("reading {} for {id}: {error}", path.display()))?;
                    if text.is_empty() {
                        return Err(format!("empty {name} for {id}").into());
                    }
                    fs::write(package.join(&relative), text)?;
                    files.push(relative);
                }
                (id, files)
            } else {
                return Err(format!("missing source-backed notice for {id}").into());
            };
            if texts.is_empty() || texts.iter().any(|p| !package.join(p).is_file()) {
                return Err(format!("missing notice text for {key}").into());
            }
            graph.insert(key.clone());
            inventory.insert(
                key,
                json!({"name":crate_name, "version":version, "texts":texts}),
            );
        }
        targets.insert(name, graph);
    }
    let out =
        json!({"port_notice_source":"m70-preview", "build_graphs":targets, "packages":inventory});
    fs::write(
        package.join("physics-dependencies.json"),
        format!("{}\n", serde_json::to_string_pretty(&out)?),
    )?;
    Ok(())
}
