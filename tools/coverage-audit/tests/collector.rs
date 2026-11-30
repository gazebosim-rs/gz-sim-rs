// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(target_os = "linux")]
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::Write,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
    process::Command,
};

fn ok(cmd: &mut Command) -> Vec<u8> {
    let o = cmd.output().unwrap();
    assert!(
        o.status.success(),
        "{cmd:?}: {}",
        String::from_utf8_lossy(&o.stderr)
    );
    o.stdout
}
fn json_read(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

struct Graph {
    dir: tempfile::TempDir,
    request: Value,
    tools: PathBuf,
    raws: [PathBuf; 2],
    bins: [PathBuf; 3],
}
impl Graph {
    fn new() -> Self {
        let dir = tempfile::tempdir().unwrap();
        let d = dir.path();
        let tools = Path::new(
            std::str::from_utf8(&ok(Command::new("rustc").args(["--print", "target-libdir"])))
                .unwrap()
                .trim(),
        )
        .parent()
        .unwrap()
        .join("bin");
        let bins = ["robot", "build-script-build", "unused"].map(|n| d.join(n));
        let raws = ["worker-101-9001_0.profraw", "102-9001_0.profraw"].map(|n| d.join(n));
        let src = d.join("main.rs");
        fs::write(&src, "fn main() { std::hint::black_box(19usize); }").unwrap();
        for (i, p) in bins.iter().enumerate() {
            ok(Command::new("rustc")
                .args([
                    "--edition=2024",
                    "-Cinstrument-coverage",
                    "-Clink-arg=-Wl,--build-id=sha1",
                    "--crate-name",
                ])
                .arg(format!("part{i}"))
                .arg(&src)
                .arg("-o")
                .arg(p));
            if let Some(raw) = raws.get(i) {
                ok(Command::new(p).env("LLVM_PROFILE_FILE", raw));
            }
            fs::set_permissions(p, fs::Permissions::from_mode(0o444)).unwrap();
        }
        let inputs = d.join("raw-inputs.txt");
        Self::inputs(&inputs, &raws);
        let merged = d.join("merged.profdata");
        ok(Command::new(tools.join("llvm-profdata"))
            .args(["merge", "--failure-mode=any", "-sparse"])
            .args(&raws)
            .arg("-o")
            .arg(&merged));
        let request = json!({"llvm_bin":tools,"source":d,"raw_inputs":inputs,"selected":[&bins[0],&bins[2]],"cargo_filenames":bins,"selection":src,"full_json":src,"owned_lcov":src,"merged_profile":merged});
        Self {
            dir,
            request,
            tools,
            raws,
            bins,
        }
    }
    fn inputs(p: &Path, rows: &[PathBuf]) {
        let mut f = fs::File::create(p).unwrap();
        for row in rows {
            writeln!(f, "{}", row.display()).unwrap();
        }
    }
    fn run(&self, r: &Value, name: &str, err: Option<&str>) -> PathBuf {
        let out = self.dir.path().join(name);
        let file = self.dir.path().join("request.json");
        fs::write(&file, serde_json::to_vec(r).unwrap()).unwrap();
        let o = Command::new(env!("CARGO_BIN_EXE_gz-coverage-collect"))
            .arg(file)
            .arg(&out)
            .output()
            .unwrap();
        match err {
            Some(why) => {
                let text = String::from_utf8_lossy(&o.stderr);
                assert!(!o.status.success() && text.contains(why), "{why}: {text}");
                assert!(!out.exists());
            }
            None => assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stderr)),
        }
        out
    }
}

#[test]
fn merges_actual_modules_preserving_unused_targets_and_active_build_scripts() {
    let g = Graph::new();
    let root = g.run(&g.request, "evidence", None);
    let manifest = json_read(&root.join("manifest.json"));
    let provenance = json_read(&root.join("provenance.json"));
    let entries = manifest["objects"].as_array().unwrap();
    assert_eq!(entries.len(), 3);
    let mut selected = 0;
    let mut active = 0;
    for entry in entries {
        let id = entry["build_id"].as_str().unwrap();
        let image = ok(Command::new("zstd")
            .args(["-dqc", "--"])
            .arg(entry["elf"].as_str().unwrap()));
        assert_eq!(format!("{:x}", Sha256::digest(&image)), entry["elf_sha256"]);
        let origin = &provenance["objects"][id];
        selected += origin["selected"].as_array().unwrap().len();
        let paths = entry["profiles"].as_array().unwrap();
        if let Some(profile) = paths.first() {
            assert_eq!(paths.len(), 1);
            let report = ok(Command::new(g.tools.join("llvm-profdata"))
                .args(["show", "--binary-ids"])
                .arg(profile.as_str().unwrap()));
            assert_eq!(
                String::from_utf8(report)
                    .unwrap()
                    .split_once("Binary IDs:")
                    .unwrap()
                    .1
                    .trim(),
                id
            );
            assert_eq!(
                provenance["modules"][id]["raw"].as_object().unwrap().len(),
                1
            );
            active += 1;
        } else {
            assert_eq!(origin["selected"], json!([&g.bins[2]]));
        }
    }
    assert_eq!((selected, active), (2, 2));
}

#[test]
fn rejects_missing_files_unresolved_ids_ambiguous_executables_and_truncated_counts() {
    let g = Graph::new();
    let d = g.dir.path();
    let r = |key: &str, value: Value| {
        let mut r = g.request.clone();
        r[key] = value;
        r
    };
    g.run(
        &r("cargo_filenames", json!([&g.bins[0], &g.bins[2]])),
        "orphan",
        Some("no Cargo artifact"),
    );
    g.run(
        &r("selected", json!([d.join("absent")])),
        "absent",
        Some("missing or non-absolute"),
    );
    let impostor = d.join("impostor");
    let mut elf = fs::read(&g.bins[0]).unwrap();
    elf.extend_from_slice(b"different artifact");
    fs::write(&impostor, elf).unwrap();
    let mut candidates = g.bins.to_vec();
    candidates.push(impostor);
    g.run(
        &r("cargo_filenames", json!(candidates)),
        "two-elfs",
        Some("different Cargo executables"),
    );
    let single = d.join("single.profdata");
    ok(Command::new(g.tools.join("llvm-profdata"))
        .args(["merge", "-sparse"])
        .arg(&g.raws[0])
        .arg("-o")
        .arg(&single));
    g.run(
        &r("merged_profile", json!(single)),
        "mismatch",
        Some("disagree with the complete merged profile"),
    );

    let inputs = d.join("fault-inputs.txt");
    let bad = d.join("bad-9001_0.profraw");
    let req = r("raw_inputs", json!(inputs));
    Graph::inputs(&inputs, &[bad.clone(), g.raws[0].clone()]);
    g.run(&req, "missing-raw", Some("missing or non-absolute"));
    fs::write(&bad, &fs::read(&g.raws[1]).unwrap()[..123]).unwrap();
    g.run(&req, "truncated", Some("llvm-profdata"));
    fs::write(
        &bad,
        [fs::read(&g.raws[0]).unwrap(), fs::read(&g.raws[1]).unwrap()].concat(),
    )
    .unwrap();
    g.run(&req, "ambiguous", Some("ambiguous build IDs in one raw"));
    let mut without_id = fs::read(&g.raws[1]).unwrap();
    without_id[16..24].fill(0);
    fs::write(&bad, without_id).unwrap();
    g.run(&req, "no-id", Some("lacks a binary ID"));
    Graph::inputs(&inputs, &[g.raws[0].clone(), g.raws[0].clone()]);
    g.run(&req, "duplicate", Some("duplicate raw input"));
}

#[test]
fn preserves_the_original_feature_disabled_test_without_a_map_or_a_raw_profile() {
    let g = Graph::new();
    let d = g.dir.path();
    let source = d.join("feature_test.rs");
    fs::write(&source, "#![cfg(feature = \"gpu\")]\n#[test] fn device() { assert!(std::hint::black_box(true)); }\n").unwrap();
    let binary = d.join("gpu-integration");
    ok(Command::new("rustc")
        .args([
            "--edition=2024",
            "--test",
            "-Cinstrument-coverage",
            "-Clink-arg=-Wl,--build-id=sha1",
        ])
        .arg(&source)
        .arg("-o")
        .arg(&binary));
    // Probe the compiled test list separately from the observed qualification run.
    let listing = ok(Command::new(&binary)
        .env("LLVM_PROFILE_FILE", "/dev/null")
        .arg("--list"));
    assert!(String::from_utf8(listing).unwrap().contains("0 tests"));
    let baseline = g.run(&g.request, "baseline", None);
    let mut request = g.request.clone();
    request["selected"]
        .as_array_mut()
        .unwrap()
        .push(json!(binary));
    request["cargo_filenames"]
        .as_array_mut()
        .unwrap()
        .push(json!(binary));
    let root = g.run(&request, "scoped-evidence", None);
    let notes = String::from_utf8(ok(Command::new(g.tools.join("llvm-readobj"))
        .arg("--notes")
        .arg(&binary)))
    .unwrap();
    let id = notes
        .lines()
        .find_map(|l| l.trim().strip_prefix("Build ID: "))
        .unwrap();
    let manifest = json_read(&root.join("manifest.json"));
    assert!(
        manifest["objects"]
            .as_array()
            .unwrap()
            .iter()
            .all(|o| o["build_id"] != id)
    );
    let provenance = json_read(&root.join("provenance.json"));
    let baseline = json_read(&baseline.join("provenance.json"));
    assert_eq!(provenance["modules"], baseline["modules"]);
    for (mapped_id, origin) in baseline["objects"].as_object().unwrap() {
        assert_eq!(&provenance["objects"][mapped_id], origin);
    }
    assert_eq!(
        provenance["objects"].as_object().unwrap().len(),
        baseline["objects"].as_object().unwrap().len() + 1
    );
    let record = &provenance["objects"][id];
    assert_eq!(record["role"], "selected_without_coverage_sections");
    assert_eq!(record["selected"], json!([binary]));
    assert_eq!(record["present_coverage_sections"], json!([]));
    assert_eq!(record["raw_profiles"], 0);
    assert!(provenance["modules"].get(id).is_none());
    let digest = format!("{:x}", Sha256::digest(fs::read(&binary).unwrap()));
    assert_eq!(
        record["cargo_artifacts"][binary.to_str().unwrap()]["sha256"],
        digest
    );
    let saved = root.join(record["original_elf_zstd"].as_str().unwrap());
    assert_eq!(
        format!("{:x}", Sha256::digest(fs::read(&saved).unwrap())),
        record["compressed"]["sha256"]
    );
    assert_eq!(
        ok(Command::new("zstd").args(["-dqc", "--"]).arg(saved)),
        fs::read(&binary).unwrap()
    );

    // Running the same empty test harness can emit a build ID even with zero functions.
    let raw = d.join("feature-disabled.profraw");
    ok(Command::new(&binary)
        .env("LLVM_PROFILE_FILE", &raw)
        .arg("--list"));
    let mut observed = g.raws.to_vec();
    observed.push(raw);
    let inputs = d.join("observed.txt");
    Graph::inputs(&inputs, &observed);
    let profile = d.join("observed.profdata");
    ok(Command::new(g.tools.join("llvm-profdata"))
        .args(["merge", "-sparse"])
        .args(&observed)
        .arg("-o")
        .arg(&profile));
    request["raw_inputs"] = json!(inputs);
    request["merged_profile"] = json!(profile);
    g.run(
        &request,
        "observed-empty",
        Some("active Cargo object has no coverage sections"),
    );
}

#[test]
fn refuses_partial_sections_and_active_objects_without_coverage_sections() {
    let g = Graph::new();
    let d = g.dir.path();
    for (index, opt, label, why) in [
        (
            2,
            vec!["--remove-section=__llvm_covfun"],
            "partial",
            "incomplete coverage sections",
        ),
        (
            0,
            vec![
                "--remove-section=__llvm_covfun",
                "--remove-section=__llvm_covmap",
                "--remove-section=__llvm_prf_names",
            ],
            "active",
            "active Cargo object has no coverage sections",
        ),
    ] {
        let file = d.join(format!("{label}.elf"));
        ok(Command::new(g.tools.join("llvm-objcopy"))
            .args(opt)
            .arg(&g.bins[index])
            .arg(&file));
        let mut inputs = g.bins.to_vec();
        inputs[index] = file;
        let mut request = g.request.clone();
        request["selected"] = json!([&inputs[0], &inputs[2]]);
        request["cargo_filenames"] = json!(inputs);
        g.run(&request, label, Some(why));
    }
}
