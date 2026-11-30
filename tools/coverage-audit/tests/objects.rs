// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compile two independently identified binaries against one source and exercise opposite contacts.
use serde_json::{Value, json};
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
};

fn success(cmd: &mut Command) -> Vec<u8> {
    let out = cmd.output().unwrap();
    assert!(
        out.status.success(),
        "{cmd:?}: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    out.stdout
}
fn audit(dir: &Path, manifest: &Value, check: bool) -> Output {
    let path = dir.join("evidence.json");
    fs::write(&path, manifest.to_string()).unwrap();
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-production-coverage-audit"));
    if check {
        cmd.arg("--check");
    }
    cmd.arg("--object-evidence").arg(path).output().unwrap()
}

#[test]
fn both_observed_branches_survive_object_order_and_counter_substitution_fails() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    let src = dir.join("crates/contact/src/lib.rs");
    fs::create_dir_all(src.parent().unwrap()).unwrap();
    fs::write(
        dir.join("Cargo.toml"),
        "[workspace]\nmembers=['crates/contact']\nresolver='3'\n",
    )
    .unwrap();
    fs::write(
        dir.join("crates/contact/Cargo.toml"),
        "[package]\nname='contact'\nversion='0.0.1'\nedition='2024'\n",
    )
    .unwrap();
    fs::write(
        &src,
        concat!(
            "#[inline(never)]\n",
            "pub fn normal(landing: bool) -> u64 {\n",
            "    if landing {\n",
            "        17\n",
            "    } else {\n",
            "        3\n",
            "    }\n",
            "}\n",
            "pub fn unused() -> u64 { 29 }\n",
            "#[test] fn physically_observed() {\n",
            "    let landing=std::hint::black_box(cfg!(landing));\n",
            "    assert_eq!(normal(landing), if landing {17} else {3});\n",
            "}\n",
        ),
    )
    .unwrap();
    success(
        Command::new("cargo")
            .current_dir(dir)
            .args(["generate-lockfile", "--offline"]),
    );
    let lib = String::from_utf8(success(
        Command::new("rustc").args(["--print", "target-libdir"]),
    ))
    .unwrap();
    let llvm = Path::new(lib.trim()).parent().unwrap().join("bin");
    let prof = llvm.join("llvm-profdata");
    let mut objects = Vec::new();
    let mut elfs = Vec::new();
    let mut profiles = Vec::new();
    for role in ["landing", "resting"] {
        let elf = dir.join(role);
        let raw = dir.join(format!("{role}.profraw"));
        let indexed = dir.join(format!("{role}.profdata"));
        success(
            Command::new("rustc")
                .args([
                    "--edition=2024",
                    "--test",
                    "--crate-name",
                    "contact",
                    "-C",
                    "instrument-coverage",
                    "--cfg",
                    role,
                ])
                .arg(&src)
                .arg("-o")
                .arg(&elf),
        );
        success(
            Command::new(&elf)
                .env("LLVM_PROFILE_FILE", &raw)
                .arg("--exact")
                .arg("physically_observed"),
        );
        success(
            Command::new(&prof)
                .args(["merge", "--failure-mode=any", "-sparse", "-o"])
                .arg(&indexed)
                .arg(&raw),
        );
        let notes = String::from_utf8(success(
            Command::new(llvm.join("llvm-readobj"))
                .arg("--notes")
                .arg(&elf),
        ))
        .unwrap();
        let id = notes
            .lines()
            .find_map(|line| line.trim().strip_prefix("Build ID: "))
            .unwrap();
        objects.push(json!({"elf":elf,"build_id":id,"profiles":[indexed]}));
        elfs.push(elf);
        profiles.push(indexed);
    }
    let merged = dir.join("all.profdata");
    success(
        Command::new(&prof)
            .args(["merge", "--failure-mode=any", "-sparse", "-o"])
            .arg(&merged)
            .args(&profiles),
    );
    let canonical = |format: &str, destination: &PathBuf| {
        let mut cmd = Command::new(llvm.join("llvm-cov"));
        cmd.args(["export", "--fatal-warnings"])
            .arg(format!("-format={format}"))
            .arg("-instr-profile")
            .arg(&merged);
        for elf in &elfs {
            cmd.arg("-object").arg(elf);
        }
        fs::write(destination, success(&mut cmd)).unwrap();
    };
    let full = dir.join("full.json");
    let lcov = dir.join("owned.lcov");
    canonical("text", &full);
    canonical("lcov", &lcov);
    let selection = dir.join("selection.json");
    fs::write(&selection,json!({"profile":"headless","files":{"crates/contact/src/lib.rs":"contact"},"changed":{"crates/contact/src/lib.rs":[4,6,9]}}).to_string()).unwrap();
    let mut manifest = json!({"source":dir,"selection":selection,"full_json":full,"owned_lcov":lcov,"merged_profile":merged,"objects":objects});
    let first = audit(dir, &manifest, false);
    assert!(
        first.status.success(),
        "{}",
        String::from_utf8_lossy(&first.stderr)
    );
    let receipt: Value = serde_json::from_slice(&first.stdout).unwrap();
    assert_eq!(
        receipt["workspace"]["observed"]["production"]["changed_lines"],
        json!([2, 3])
    );
    manifest["objects"].as_array_mut().unwrap().reverse();
    assert_eq!(audit(dir, &manifest, false).stdout, first.stdout);
    let strict = audit(dir, &manifest, true);
    assert!(!strict.status.success());
    assert_eq!(strict.stdout, first.stdout);
    assert!(String::from_utf8_lossy(&strict.stderr).contains("production"));
    let mut swapped = manifest.clone();
    swapped["objects"][0]["profiles"] = swapped["objects"][1]["profiles"].clone();
    let mismatch = audit(dir, &swapped, false);
    assert!(!mismatch.status.success());
    assert!(String::from_utf8_lossy(&mismatch.stderr).contains("counter build ID differs"));
    let mut missing = manifest.clone();
    missing["objects"].as_array_mut().unwrap().pop();
    let mismatch = audit(dir, &missing, false);
    assert!(!mismatch.status.success());
    assert!(String::from_utf8_lossy(&mismatch.stderr).contains("unaccounted binary IDs"));
    let quiet_raw = dir.join("quiet.profraw");
    success(
        Command::new(&elfs[0])
            .env("LLVM_PROFILE_FILE", &quiet_raw)
            .arg("--list"),
    );
    let quiet = dir.join("quiet.profdata");
    success(
        Command::new(&prof)
            .args(["merge", "--failure-mode=any", "-sparse", "-o"])
            .arg(&quiet)
            .arg(quiet_raw),
    );
    let mut lost = manifest.clone();
    lost["objects"][1]["profiles"] = json!([quiet]);
    let mismatch = audit(dir, &lost, false);
    assert!(!mismatch.status.success());
    assert!(
        String::from_utf8_lossy(&mismatch.stderr).contains("per-object counters differ"),
        "{}",
        String::from_utf8_lossy(&mismatch.stderr)
    );
    let mut tampered = manifest.clone();
    tampered["objects"][0]["elf_sha256"] = json!("0".repeat(64));
    let mismatch = audit(dir, &tampered, false);
    assert!(!mismatch.status.success());
    assert!(String::from_utf8_lossy(&mismatch.stderr).contains("SHA-256 differs"));
    let mut wrong = manifest;
    wrong["merged_profile"] = json!(profiles[0]);
    assert!(!audit(dir, &wrong, false).status.success());
}
