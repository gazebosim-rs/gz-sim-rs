// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::io::{BufWriter, Write};

pub(super) fn save<T: Serialize>(
    path: &Path,
    rows: &[T],
    frames: Vec<(String, String)>,
) -> Result<()> {
    save_at(path, rows, frames, Duration::ZERO)
}

pub(super) fn save_at<T: Serialize>(
    path: &Path,
    rows: &[T],
    frames: Vec<(String, String)>,
    origin: Duration,
) -> Result<()> {
    let file = fs::File::create(path.join("trace.jsonl"))?;
    write_trace(BufWriter::new(file), rows)?;
    gz_sim_cli::export_archive_at(&path.join("replay"), Default::default(), 0, origin, frames)?;
    Ok(())
}

fn write_trace<T: Serialize>(mut out: impl Write, rows: &[T]) -> Result<()> {
    for row in rows {
        serde_json::to_writer(&mut out, row)?;
        out.write_all(b"\n")?;
    }
    out.flush()?;
    Ok(())
}

#[cfg(test)]
#[path = "recording_tests.rs"]
mod tests;
