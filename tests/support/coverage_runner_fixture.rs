// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Small libtest target used by the native coverage runner's regression tests.
use std::{env, fs::File, io::Write, path::PathBuf, process};

fn record(name: &str) {
    if let Some(expected) = env::var_os("GZ_RUNNER_FIXTURE_EXPECT_CWD") {
        assert_eq!(env::current_dir().unwrap(), PathBuf::from(expected));
        assert_eq!(env::var("GZ_RUNNER_FIXTURE_CONTEXT").unwrap(), "caller-env");
    }
    let directory = PathBuf::from(env::var_os("GZ_RUNNER_FIXTURE_DIR").unwrap());
    let mut file = File::create_new(directory.join(name)).unwrap();
    write!(file, "{}", process::id()).unwrap();
}

#[test]
fn first() {
    record("first");
    println!("first fixture diagnostic");
}

#[test]
fn second() {
    record("second");
    assert_eq!(env::var("GZ_RUNNER_FIXTURE_FAIL").unwrap(), "0");
}

#[test]
#[ignore = "only selected on an explicit ignored run"]
fn dormant() {
    record("dormant");
}
