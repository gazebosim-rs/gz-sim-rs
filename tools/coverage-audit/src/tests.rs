// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[test]
fn shared_instantiations_take_maxima_and_keep_production_ownership() {
    let mut group = Group {
        test: true,
        metrics: Metrics::default(),
        positions: Default::default(),
    };
    let m = Metrics {
        regions: [1, 2],
        lines: [1, 1],
        ..Default::default()
    };
    group.merge(
        true,
        &m,
        &[[1, 1, 1, 2, 1, 0, 0, 0], [2, 1, 2, 2, 0, 0, 0, 0]],
    );
    group.merge(
        false,
        &m,
        &[[1, 1, 1, 2, 0, 0, 0, 0], [2, 1, 2, 2, 1, 0, 0, 0]],
    );
    assert!(!group.test);
    assert_eq!(group.metrics.regions, [1, 2]);
    assert!(group.positions.values().all(|v| *v));
}
#[test]
fn changed_lines_use_new_hunk_ranges_and_ignore_deletions() {
    assert_eq!(
        changed_hunks("@@ -1 +1 @@\n-a\n+b\n@@ -7,3 +7,0 @@\n@@ -10,0 +9,3 @@ inserted").unwrap(),
        [1..2, 7..7, 9..12]
    );
    assert!(relative("root/crates/pkg/src/../../bad.rs").is_err());
}

#[test]
fn complete_audit_reconciles_files_and_profile_and_refuses_a_mismatched_archive() {
    use serde_json::json;
    let temp = tempfile::tempdir().unwrap();
    let root = temp.path().join("source");
    let dir = root.join("crates/demo/src");
    fs::create_dir_all(&dir).unwrap();
    fs::write(
        root.join("Cargo.toml"),
        "[workspace]\nmembers=['crates/demo']\nresolver='3'\n",
    )
    .unwrap();
    fs::write(
        dir.parent().unwrap().join("Cargo.toml"),
        "[package]\nname='demo'\nversion='0.0.1'\nedition='2024'\n",
    )
    .unwrap();
    fs::write(
        dir.join("lib.rs"),
        "pub fn value()->u32 { 1 }\n#[cfg(test)]\nmod tests {\n    #[test] fn sample() {}\n}\n",
    )
    .unwrap();
    output(
        Command::new("cargo")
            .args(["generate-lockfile", "--offline"])
            .current_dir(&root),
    )
    .unwrap();
    for args in [
        vec!["init", "-q"],
        vec!["add", "."],
        vec![
            "-c",
            "user.name=coverage",
            "-c",
            "user.email=coverage@localhost",
            "-c",
            "commit.gpgsign=false",
            "commit",
            "-qm",
            "fixture",
        ],
    ] {
        output(Command::new("git").args(args).current_dir(&root)).unwrap();
    }
    let head = output(
        Command::new("git")
            .args(["rev-parse", "HEAD"])
            .current_dir(&root),
    )
    .unwrap();
    let path = "/runner/source/crates/demo/src/lib.rs";
    let full = temp.path().join("full.json");
    let owned = temp.path().join("owned.json");
    let lcov = temp.path().join("owned.info");
    let summary = temp.path().join("summary.json");
    let functions = [(1, 0), (4, 1)]
        .map(|(line, hit)| json!({"filenames":[path],"regions":[[line,5,line,20,hit,0,0,0]]}));
    fs::write(&full, json!({"data":[{"functions":functions}]}).to_string()).unwrap();
    let totals = json!({"regions":{"covered":1,"count":2},"lines":{"covered":1,"count":2}});
    fs::write(
        &owned,
        json!({"data":[{"files":[{"filename":path,"summary":totals}]}]}).to_string(),
    )
    .unwrap();
    fs::write(&lcov, format!("SF:{path}\nDA:1,0\nDA:4,1\nend_of_record\n")).unwrap();
    let metrics = json!({"regions":[1,2],"lines":[1,2],"changed_lines":[1,2]});
    let mut receipt = json!({"source_commit":head.trim(),"comparison_base":"0".repeat(40),"profile":"headless","crates":{"demo":metrics},"workspace":metrics});
    fs::write(&summary, receipt.to_string()).unwrap();
    let mut args = vec![root.to_str().unwrap().to_owned(), "headless".to_owned()];
    args.extend([full, owned, lcov, summary.clone()].map(|p| p.to_str().unwrap().to_owned()));
    let report = audit(&args).unwrap();
    // The staged verifier has the actual source bytes and selected diff lines,
    // but its isolated export deliberately contains no Git repository.
    let live = temp.path().join("selection.json");
    let file = "crates/demo/src/lib.rs";
    let mut selection = json!({"profile":"headless","files":{file:"demo"},"changed":{file:[1]}});
    fs::write(&live, selection.to_string()).unwrap();
    let mut live_args = args.clone();
    *live_args.last_mut().unwrap() = live.display().to_string();
    let live_report = audit_current(&live_args).unwrap();
    assert_eq!(live_report.workspace.production.regions, [0, 1]);
    assert_eq!(live_report.workspace.production.changed_lines, [0, 1]);
    assert_eq!(
        live_report
            .workspace
            .source_identified_test_only
            .changed_lines,
        [0, 0]
    );
    selection["files"]["crates/demo/src/missing.rs"] = json!("demo");
    fs::write(&live, selection.to_string()).unwrap();
    assert!(
        audit_current(&live_args)
            .err()
            .unwrap()
            .to_string()
            .contains("owned file")
    );
    assert_eq!(report.workspace.production.regions, [0, 1]);
    assert_eq!(
        report.workspace.source_identified_test_only.changed_lines,
        [1, 1]
    );
    receipt["workspace"]["regions"] = json!([2, 2]);
    fs::write(&summary, receipt.to_string()).unwrap();
    assert!(
        audit(&args)
            .err()
            .unwrap()
            .to_string()
            .contains("registered workspace metrics differ")
    );
}

#[test]
fn release_check_uses_strict_integer_thresholds_and_accepts_an_empty_diff() {
    let mut metrics = Metrics {
        regions: [95, 100],
        lines: [96, 100],
        changed_lines: [0, 0],
    };
    assert_eq!(
        failed_metrics("scene", &metrics),
        ["scene regions 95/100 must exceed 95%"]
    );
    metrics.regions = [u64::MAX, u64::MAX];
    assert!(failed_metrics("scene", &metrics).is_empty());
    metrics.lines = [0, 0];
    metrics.changed_lines = [19, 20];
    assert_eq!(
        failed_metrics("scene", &metrics),
        [
            "scene lines 0/0 must exceed 95%",
            "scene changed lines 19/20 must exceed 95%"
        ]
    );
}
