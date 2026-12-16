// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Test-only camera TCP isolation; no application behavior or deadline is changed.
use std::{
    net::TcpListener,
    path::PathBuf,
    process::{Command, Stdio},
};

const CHILD: &str = "GZ_AUTOMATIC_CAMERA_TEST";
const HOST_NAMESPACE: &str = "GZ_AUTOMATIC_CAMERA_HOST_NETNS";
const ADDRESS: &str = "GZ_AUTOMATIC_CAMERA_HOST_ADDRESS";

fn selected_child_succeeded(stdout: &str, test: &str) -> bool {
    let prefix = format!("test {test} ... ");
    let mut header = false;
    let mut selected = false;
    let mut completed = false;
    let mut summary = false;
    for line in stdout.lines().filter(|line| !line.trim().is_empty()) {
        if line.starts_with("running ") {
            if line != "running 1 test" || header || selected || summary {
                return false;
            }
            header = true;
        } else if line.starts_with("test result:") {
            if !selected || !completed || summary {
                return false;
            }
            let Some(tail) =
                line.strip_prefix("test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; ")
            else {
                return false;
            };
            let Some((filtered, elapsed)) = tail.split_once(" filtered out; finished in ") else {
                return false;
            };
            if filtered.parse::<usize>().is_err()
                || !elapsed.strip_suffix('s').is_some_and(|seconds| {
                    seconds
                        .parse::<f64>()
                        .is_ok_and(|seconds| seconds.is_finite() && seconds >= 0.0)
                })
            {
                return false;
            }
            summary = true;
        } else if line.starts_with("test ") {
            if !header || selected || summary {
                return false;
            }
            let Some(suffix) = line.strip_prefix(prefix.as_str()) else {
                return false;
            };
            selected = true;
            if suffix == "ok" {
                completed = true;
            } else if matches!(suffix, "FAILED" | "ignored") {
                return false;
            }
        } else if line == "ok" {
            if !selected || completed || summary {
                return false;
            }
            completed = true;
        } else if matches!(line, "FAILED" | "ignored") {
            return false;
        }
    }
    header && selected && completed && summary
}

/// Return true in the parent after one successful exact child test. Each child
/// owns its network namespace; it still runs the test's original single-attempt
/// binds, bounded frames and unchanged worker lifecycle assertions.
pub fn child(test: &str, outer_seconds: u32) -> bool {
    if let Some(selected) = std::env::var_os(CHILD) {
        assert_eq!(selected, test);
        assert_ne!(
            std::fs::read_link("/proc/self/ns/net").unwrap(),
            PathBuf::from(std::env::var_os(HOST_NAMESPACE).unwrap()),
            "camera test did not enter a private network namespace"
        );
        // This address stays occupied in the parent throughout this test.
        let witness = TcpListener::bind(std::env::var(ADDRESS).unwrap()).unwrap();
        assert!(witness.local_addr().unwrap().ip().is_loopback());
        return false;
    }
    let host = TcpListener::bind("127.0.0.2:0").unwrap();
    let address = host.local_addr().unwrap();
    // The outer watchdog owns/reaps the child group. It is separate from the
    // unchanged per-operation/readback/shutdown deadlines inside the test.
    let output = Command::new("timeout")
        .args([
            "--signal=KILL",
            &format!("{outer_seconds}s"),
            "unshare",
            "-Urn",
            "--",
            "sh",
            "-c",
            "ip link set dev lo up && exec \"$@\"",
            "camera-test",
        ])
        .arg(std::env::current_exe().unwrap())
        .args(["--exact", test, "--nocapture"])
        .env(CHILD, test)
        .env(
            HOST_NAMESPACE,
            std::fs::read_link("/proc/self/ns/net").unwrap(),
        )
        .env(ADDRESS, address.to_string())
        .stdin(Stdio::null())
        .output()
        .unwrap();
    let stdout = String::from_utf8(output.stdout).unwrap();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "{}: {stdout} {stderr}",
        output.status
    );
    assert!(
        selected_child_succeeded(&stdout, test),
        "camera child did not execute exactly one test: {stdout}"
    );
    assert_eq!(host.local_addr().unwrap(), address);
    assert_eq!(
        TcpListener::bind(address).unwrap_err().kind(),
        std::io::ErrorKind::AddrInUse
    );
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn transcript(row: &str) -> String {
        format!(
            "running 1 test\n{row}\n\ntest result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 4 filtered out; finished in 0.01s\n"
        )
    }

    #[test]
    fn selected_success_allows_owned_diagnostics_before_the_completion() {
        assert!(selected_child_succeeded(
            &transcript("test selected ... ok"),
            "selected"
        ));
        assert!(selected_child_succeeded(
            &transcript(
                "test selected ... R11 owned worker retired: lifetime and exact identity absent\nR11 actual paired GPU/wire course complete\nok"
            ),
            "selected"
        ));
    }

    #[test]
    fn child_protocol_rejects_other_missing_failed_or_duplicate_results() {
        let valid = transcript("test selected ... ok");
        for invalid in [
            transcript("test other ... ok"),
            transcript("test selected_extra ... ok"),
            transcript("test selected ... owned diagnostic"),
            transcript("test selected ... FAILED"),
            transcript("test selected ... ignored"),
            transcript("test selected ... ok\nok"),
            transcript("test selected ... ok\ntest other ... ok"),
            valid.replace("1 passed; 0 failed", "0 passed; 1 failed"),
            valid.replace("0 ignored", "1 ignored"),
            valid.replace("running 1 test", "running 0 tests"),
            valid.replace("running 1 test", "running 1 test\nrunning 1 test"),
            valid.replace("0.01s", "NaNs"),
            format!("{valid}{valid}"),
            String::new(),
        ] {
            assert!(!selected_child_succeeded(&invalid, "selected"), "{invalid}");
        }
    }

    #[test]
    fn actual_nocapture_child_diagnostics_preserve_exact_single_test_proof() {
        const MARKER: &str = "GZ_CAMERA_PROTOCOL_REGRESSION_CHILD";
        let full = concat!(
            module_path!(),
            "::actual_nocapture_child_diagnostics_preserve_exact_single_test_proof"
        );
        let test = full.split_once("::").unwrap().1;
        if let Some(selected) = std::env::var_os(MARKER) {
            assert_eq!(selected, test);
            println!("owned worker retirement diagnostic before the libtest completion");
            return;
        }
        let output = Command::new("timeout")
            .args(["--signal=KILL", "5s"])
            .arg(std::env::current_exe().unwrap())
            .args(["--exact", test, "--nocapture", "--test-threads=1"])
            .env(MARKER, test)
            .stdin(Stdio::null())
            .output()
            .unwrap();
        let stdout = String::from_utf8(output.stdout).unwrap();
        assert!(output.status.success(), "{}: {stdout}", output.status);
        assert!(selected_child_succeeded(&stdout, test), "{stdout}");
        assert!(stdout.contains("owned worker retirement diagnostic"));
    }
}
