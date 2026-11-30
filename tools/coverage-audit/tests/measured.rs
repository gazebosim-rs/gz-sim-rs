// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Verify that real LLVM coverage from a passing test cannot hide an unused production API.
use serde_json::{Value, json};
use std::{fs, path::Path, process::Command};

fn run(command: &mut Command) -> String {
    let result = command.output().unwrap();
    assert!(
        result.status.success(),
        "{command:?}: {}",
        String::from_utf8_lossy(&result.stderr)
    );
    String::from_utf8(result.stdout).unwrap()
}

#[test]
fn a_successful_test_cannot_qualify_an_unexercised_api() {
    let scratch = tempfile::tempdir().unwrap();
    let root = scratch.path();
    let crate_dir = root.join("models/physics-fixture");
    fs::create_dir_all(crate_dir.join("src")).unwrap();
    fs::write(
        root.join("Cargo.toml"),
        "[workspace]\nmembers=['models/physics-fixture']\nresolver='3'\n",
    )
    .unwrap();
    fs::write(
        crate_dir.join("Cargo.toml"),
        "[package]\nname='physics-probe'\nversion='0.0.1'\nedition='2024'\n",
    )
    .unwrap();
    let source = crate_dir.join("src/lib.rs");
    let mut text = String::from(concat!(
        "pub fn step() -> i64 { 1 }\n",
        "pub fn impulse() -> i64 { 2 }\n",
        "#[cfg(all(test, not(feature = \"extra\")))]\n",
        "mod tests {\n",
        "#[test] fn scene() { observations(); }\n",
        "fn observations() {\n",
        "assert_eq!(super::step(), 1);\n",
    ));
    for n in 0..64 {
        text.push_str(&format!("std::hint::black_box({n});\n"));
    }
    text.push_str("}\n}\n");
    let changed: Vec<_> = (1..=text.lines().count()).collect();
    fs::write(&source, text).unwrap();
    run(Command::new("cargo")
        .current_dir(root)
        .args(["generate-lockfile", "--offline"]));
    let bin = root.join("physics-probe");
    run(Command::new("rustc")
        .arg(&source)
        .args([
            "--edition=2024",
            "--test",
            "-C",
            "instrument-coverage",
            "-o",
        ])
        .arg(&bin));
    let raw = root.join("test.profraw");
    run(Command::new(&bin).env("LLVM_PROFILE_FILE", &raw));
    let libdir = run(Command::new("rustc").args(["--print", "target-libdir"]));
    let llvm = Path::new(libdir.trim()).parent().unwrap().join("bin");
    let data = root.join("test.profdata");
    run(Command::new(llvm.join("llvm-profdata"))
        .args(["merge", "--failure-mode=any", "-sparse", "-o"])
        .arg(&data)
        .arg(raw));
    let export = || {
        let mut cmd = Command::new(llvm.join("llvm-cov"));
        cmd.args(["export", "--fatal-warnings"])
            .arg(&bin)
            .arg("-instr-profile")
            .arg(&data);
        cmd
    };
    let full = run(&mut export());
    let map: Value = serde_json::from_str(&full).unwrap();
    let files = map["data"][0]["files"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|f| f["filename"].as_str() == source.to_str())
        .collect::<Vec<_>>();
    assert_eq!(files.len(), 1);
    let summary = &files[0]["summary"];
    for metric in ["lines", "regions"] {
        assert!(
            summary[metric]["covered"].as_u64().unwrap() * 100
                > summary[metric]["count"].as_u64().unwrap() * 95,
            "expected the original whole-file gate to pass: {summary}"
        );
    }
    fs::write(root.join("full.json"), full).unwrap();
    fs::write(
        root.join("owned.json"),
        json!({"data":[{"files": files}]}).to_string(),
    )
    .unwrap();
    fs::write(
        root.join("owned.lcov"),
        run(export().arg("-format=lcov").arg("--sources").arg(&source)),
    )
    .unwrap();
    let file = "models/physics-fixture/src/lib.rs";
    fs::write(
        root.join("selection.json"),
        json!({"profile":"headless","files":{file:"physics-probe"},"changed":{file:changed}})
            .to_string(),
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_gz-production-coverage-audit"))
        .current_dir(root)
        .args([
            "--check",
            "--current",
            ".",
            "headless",
            "full.json",
            "owned.json",
            "owned.lcov",
            "selection.json",
        ])
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(1));
    let report: Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(
        report["workspace"]["production"]["changed_lines"],
        json!([1, 2])
    );
    assert_eq!(report["workspace"]["production"]["lines"], json!([1, 2]));
    let whole_diff = &report["workspace"]["registered"]["changed_lines"];
    assert!(whole_diff[0].as_u64().unwrap() * 100 > whole_diff[1].as_u64().unwrap() * 95);
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("physics-probe regions")
    );
    assert!(!root.join(".git").exists());
}
