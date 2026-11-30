// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Run the installed local physics courses and compare their published recordings.
use serde_json::Value;
use std::{
    error::Error,
    ffi::OsStr,
    fs,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn compare(a: &Path, b: &Path) -> Result<()> {
    if fs::read(a)? != fs::read(b)? {
        return Err(format!("{} differs from {}", a.display(), b.display()).into());
    }
    Ok(())
}

fn compare_replay(expected: &Path, generated: &Path) -> Result<()> {
    for name in ["manifest.json", "frames.jsonl"] {
        compare(&expected.join(name), &generated.join(name))?;
    }
    Ok(())
}

fn run<I, S>(bin: &Path, cwd: &Path, name: &str, args: I, output: &str) -> Result<()>
where
    I: IntoIterator<Item = S>,
    S: AsRef<OsStr>,
{
    let status = Command::new(bin.join(name))
        .current_dir(cwd)
        .args(args)
        .stdout(Stdio::from(fs::File::create(cwd.join(output))?))
        .status()?;
    if !status.success() {
        return Err(format!("installed {name} exited with {status}").into());
    }
    Ok(())
}

fn verify(install: &Path, out: &Path) -> Result<()> {
    let root = install.canonicalize()?;
    let bin = root.join("bin");
    let data = root.join("share/gz-sim");
    fs::create_dir(out)?;
    for trial in ["nominal", "open-jaws"] {
        run(
            &bin,
            out,
            "local_robot_foundations",
            ["cloth-course", trial, "--case", trial],
            &format!("{trial}.log"),
        )?;
        let expected = data.join("cloth-course").join(trial);
        let generated = out.join(trial);
        for name in ["world.sdf", "particle-frames.json"] {
            compare(&expected.join(name), &generated.join(name))?;
        }
        compare_replay(&expected.join("replay"), &generated.join("replay"))?;
    }
    for push in ["120", "60"] {
        let trial = format!("push-{push}");
        run(
            &bin,
            out,
            "humanoid_terrain",
            [
                &trial,
                &format!("--push-n=-{push}"),
                "--continuous",
                "--auto-landing",
                "--reference-substeps",
                "4",
            ],
            &format!("{trial}.log"),
        )?;
        let checks = data.join("humanoid-landing/checks");
        let generated = out.join(&trial);
        compare(
            &checks.join(format!("{trial}-windows.json")),
            &generated.join("landing.json"),
        )?;
        compare(
            &checks.join(format!("{trial}-result.json")),
            &generated.join("result.json"),
        )?;
        compare_replay(
            &data.join("humanoid-landing").join(trial),
            &generated.join("replay"),
        )?;
    }
    run(
        &bin,
        out,
        "kinematic_gates",
        [
            "--decks",
            "100000",
            "--ticks",
            "160",
            "--reader",
            "sparse",
            "--swept",
            "--check-lifecycle",
            "--replay",
            "warehouse",
        ],
        "warehouse.json",
    )?;
    let generated = out.join("warehouse");
    compare_replay(
        &data.join("warehouse-fleet/replay"),
        &generated.join("replay"),
    )?;
    compare(
        &data.join("warehouse-fleet/trace.json"),
        &generated.join("trace.json"),
    )?;
    let receipt: Value = serde_json::from_slice(&fs::read(out.join("warehouse.json"))?)?;
    let hash = receipt["lifecycle"]["first_sha256"]
        .as_str()
        .ok_or("missing initial fleet digest")?;
    if receipt["lifecycle"]["removed_while_paused"] != true
        || receipt["lifecycle"]["reset_first_sha256"] != hash
    {
        return Err("installed fleet did not reproduce after reset".into());
    }
    println!(
        "Installed cloth, humanoid and warehouse runs reproduced all five published recordings."
    );
    Ok(())
}
fn main() -> Result<()> {
    let args = std::env::args_os()
        .skip(1)
        .map(PathBuf::from)
        .collect::<Vec<_>>();
    let [install, out] = args.as_slice() else {
        return Err("usage: local_preview_check INSTALL FRESH_OUTPUT_DIRECTORY".into());
    };
    verify(install, out)
}
