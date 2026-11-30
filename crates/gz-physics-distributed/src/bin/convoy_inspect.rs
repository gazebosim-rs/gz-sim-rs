// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Read-only inspection and comparison of published two-sphere checkpoints.
#[path = "convoy_inspect/compare.rs"]
mod compare;
#[path = "convoy_inspect/series.rs"]
mod series;
use gz_physics_distributed::multi_sphere::inspect_published_path;
use std::{
    env,
    error::Error,
    ffi::OsStr,
    io::{self, Write},
    path::Path,
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const USAGE: &str = "usage: convoy_inspect ARCHIVE | --compare REFERENCE CANDIDATE | --series MANIFEST.json
The manifest is an ordered JSON array of {reference, candidate} path pairs relative to the manifest.";

fn main() -> Result<()> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let mut output = io::BufWriter::new(io::stdout().lock());
    match args.as_slice() {
        [flag] if flag == OsStr::new("--help") || flag == OsStr::new("-h") => {
            writeln!(output, "{USAGE}")?;
            output.flush()?;
            return Ok(());
        }
        [archive] => {
            serde_json::to_writer_pretty(&mut output, &inspect_published_path(Path::new(archive))?)?
        }
        [flag, a, b] if flag == OsStr::new("--compare") => {
            let a = inspect_published_path(Path::new(a))?;
            let b = inspect_published_path(Path::new(b))?;
            serde_json::to_writer_pretty(&mut output, &compare::Comparison::new(&a, &b)?)?
        }
        [flag, manifest] if flag == OsStr::new("--series") => serde_json::to_writer_pretty(
            &mut output,
            &series::compare_series(Path::new(manifest))?,
        )?,
        _ => return Err(USAGE.into()),
    };
    writeln!(output)?;
    output.flush()?;
    Ok(())
}
