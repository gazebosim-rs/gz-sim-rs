// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded job input, complete shift recordings and exact same-build reset replay.
use crate::command_replay::compare_frame;
use crate::warehouse_shift::{Config, Course, DURATION_MS, Frame, Scenario, WORLD};
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::Path,
    time::Duration,
};
pub type Result<T> = crate::warehouse_run::Result<T>;
const MAX_CONFIG_BYTES: u64 = 64 * 1024;
const MAX_TRACE_BYTES: u64 = 512 * 1024 * 1024;
const MAX_ROW_BYTES: usize = 64 * 1024;

/// Fully admit jobs before output creation or simulation. Unknown fields are rejected.
pub fn config(path: Option<&Path>, scenario: Scenario) -> Result<Config> {
    let config = if let Some(path) = path {
        let mut bytes = Vec::new();
        File::open(path)?
            .take(MAX_CONFIG_BYTES + 1)
            .read_to_end(&mut bytes)?;
        if bytes.len() as u64 > MAX_CONFIG_BYTES {
            return Err("shift job document exceeds 64 KiB".into());
        }
        serde_json::from_slice::<Config>(&bytes)?
    } else {
        Config::default_for(scenario)
    };
    config.validate()?;
    if config.scenario != scenario {
        return Err("job document scenario differs from --scenario".into());
    }
    Ok(config)
}

fn write_row(
    writer: &mut impl Write,
    value: &impl serde::Serialize,
    remaining: &mut u64,
) -> Result<()> {
    let row = serde_json::to_vec(value)?;
    let count = row.len() as u64 + 1;
    if row.len() >= MAX_ROW_BYTES || count > *remaining {
        return Err("shift trace exceeds bounded size".into());
    }
    writer.write_all(&row)?;
    writer.write_all(b"\n")?;
    *remaining -= count;
    Ok(())
}

fn verify_reset_frame<T: PartialEq + serde::Serialize>(
    output: &Path,
    step: u64,
    expected: &T,
    actual: &T,
) -> Result<()> {
    if expected == actual {
        return Ok(());
    }
    let difference = compare_frame(
        step,
        &serde_json::to_value(expected)?,
        &serde_json::to_value(actual)?,
    );
    std::fs::write(
        output.join("difference.json"),
        serde_json::to_vec_pretty(&difference)?,
    )?;
    Err(format!("shift reset diverged at step {step}").into())
}

/// Record every control step in two reset epochs with different caller batching.
/// `qualification_passed` means the configured scenario's assertions held; a
/// deliberately blocked shift is never described as a completed delivery shift.
pub fn run(output: &Path, config: &Config) -> Result<()> {
    config.validate()?;
    bevy_tasks::ComputeTaskPool::get_or_init(|| {
        bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
    });
    let sdf = sdformat::load_str(WORLD, "warehouse_shift.sdf", &sdformat::NoResources)?;
    let mut course = Course::new(config.clone())?;
    std::fs::create_dir(output)?;
    std::fs::write(output.join("world.sdf"), WORLD)?;
    std::fs::write(output.join("jobs.json"), serde_json::to_vec_pretty(config)?)?;
    let visuals = crate::ArchiveVisuals::new(course.simulation())?.with_viewer_lighting(true);
    let mut baseline: Vec<Frame> = Vec::new();
    for epoch in 0..2 {
        let mut observations = Vec::with_capacity(DURATION_MS as usize);
        let mut trace = BufWriter::new(File::create_new(
            output.join(format!("observations-{epoch}.jsonl")),
        )?);
        let mut budget = MAX_TRACE_BYTES;
        let mut archive = vec![visuals.frame(course.simulation(), &sdf, "default", 1)?];
        let batch = if epoch == 0 { 1 } else { 17 };
        let mut step = 0;
        while step < DURATION_MS {
            for _ in 0..batch {
                if step == DURATION_MS {
                    break;
                }
                let frame = course.advance()?;
                write_row(&mut trace, &frame, &mut budget)?;
                if epoch == 1 {
                    verify_reset_frame(output, step + 1, &baseline[step as usize], &frame)?;
                }
                observations.push(frame);
                step += 1;
                if step % 100 == 0 || step == DURATION_MS {
                    archive.push(visuals.frame(
                        course.simulation(),
                        &sdf,
                        "default",
                        archive.len() as u64 + 1,
                    )?);
                }
            }
        }
        crate::warehouse_shift::validate(&observations, config)?;
        if epoch == 0 {
            baseline = observations;
        }
        trace.flush()?;
        crate::export_archive_at(
            &output.join(format!("epoch-{epoch}")),
            visuals.files(),
            course.simulation().epoch(),
            Duration::ZERO,
            archive,
        )?;
        if epoch == 0 {
            course.reset()?;
        }
    }
    let result = serde_json::json!({
        "qualification_passed":true, "shift_completed":baseline.last().is_some_and(Frame::all_jobs_completed), "scenario":config.scenario,
        "epochs":2, "steps_per_epoch":DURATION_MS, "reset_observations_equal":true,
        "final_observation":baseline.last().ok_or("empty shift trace")?
    });
    std::fs::write(
        output.join("result.json"),
        serde_json::to_vec_pretty(&result)?,
    )?;
    println!("{result}");
    Ok(())
}

/// Stream complete traces and report the first differing simulation step/field.
pub fn compare(expected: &Path, actual: &Path) -> Result<Option<serde_json::Value>> {
    crate::warehouse_run::compare_bounded(expected, actual, DURATION_MS, MAX_TRACE_BYTES)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn job_reader_rejects_oversized_malformed_missing_and_conflicting_documents() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("jobs.json");
        assert!(config(Some(&path), Scenario::Clear).is_err());
        for data in [
            vec![b' '; MAX_CONFIG_BYTES as usize + 1],
            b"not json".to_vec(),
            b"{}".to_vec(),
        ] {
            std::fs::write(&path, data).unwrap();
            assert!(config(Some(&path), Scenario::Clear).is_err());
        }
        let valid = Config::default_for(Scenario::Temporary);
        std::fs::write(&path, serde_json::to_vec(&valid).unwrap()).unwrap();
        assert!(config(Some(&path), Scenario::Clear).is_err());
        assert_eq!(
            serde_json::to_value(config(Some(&path), Scenario::Temporary).unwrap()).unwrap(),
            serde_json::to_value(valid).unwrap()
        );
        config(None, Scenario::Clear).unwrap();
        let mut bad = serde_json::to_value(Config::default_for(Scenario::Clear)).unwrap();
        bad["schema_version"] = 99.into();
        std::fs::write(&path, serde_json::to_vec(&bad).unwrap()).unwrap();
        assert!(config(Some(&path), Scenario::Clear).is_err());
    }

    #[test]
    fn trace_bounds_and_reset_diagnostics_never_create_success() {
        let root = tempfile::tempdir().unwrap();
        let row = json!({"step":1});
        let mut bytes = Vec::new();
        let mut budget = 11;
        write_row(&mut bytes, &row, &mut budget).unwrap();
        assert_eq!(bytes, b"{\"step\":1}\n");
        assert_eq!(budget, 0);
        assert!(write_row(&mut bytes, &row, &mut budget).is_err());
        budget = MAX_TRACE_BYTES;
        assert!(write_row(&mut bytes, &"x".repeat(MAX_ROW_BYTES), &mut budget).is_err());
        assert!(write_row(&mut std::io::Cursor::new([0u8; 0]), &row, &mut budget).is_err());
        assert_eq!(budget, MAX_TRACE_BYTES);
        let a = json!({"step":1,"reservation":0,"jobs":["queued"]});
        let b = json!({"step":1,"reservation":1,"jobs":["queued"]});
        verify_reset_frame(root.path(), 1, &a, &a).unwrap();
        assert!(verify_reset_frame(root.path(), 1, &a, &b).is_err());
        let d: serde_json::Value =
            serde_json::from_slice(&std::fs::read(root.path().join("difference.json")).unwrap())
                .unwrap();
        assert_eq!(d["path"], "/reservation");
        assert!(!root.path().join("result.json").exists());
        assert!(verify_reset_frame(&root.path().join("absent"), 1, &a, &b).is_err());
    }

    #[test]
    fn comparison_admits_only_complete_contiguous_traces_and_names_job_corruption() {
        let root = tempfile::tempdir().unwrap();
        let a = root.path().join("a");
        let b = root.path().join("b");
        let rows = (1..=DURATION_MS)
            .map(|step| format!("{{\"step\":{step}}}\n"))
            .collect::<String>();
        std::fs::write(&a, &rows).unwrap();
        std::fs::write(&b, &rows).unwrap();
        assert!(compare(&a, &b).unwrap().is_none());
        for invalid in [
            String::new(),
            "not json\n".into(),
            "{\"step\":2}\n".into(),
            format!("{rows}{{\"step\":{}}}\n", DURATION_MS + 1),
        ] {
            std::fs::write(&b, invalid).unwrap();
            assert!(compare(&b, &b).is_err());
        }
        std::fs::write(&a, "{\"step\":1,\"jobs\":[\"queued\"]}\n").unwrap();
        std::fs::write(&b, "{\"step\":1,\"jobs\":[\"delivered\"]}\n").unwrap();
        assert_eq!(compare(&a, &b).unwrap().unwrap()["path"], "/jobs/0");
        assert!(compare(&a, &root.path().join("absent")).is_err());
    }
    #[test]
    fn unknown_fields_and_directory_inputs_are_rejected() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("jobs");
        assert!(config(Some(root.path()), Scenario::Clear).is_err());
        for nested in [false, true] {
            let mut value = serde_json::to_value(Config::default_for(Scenario::Clear)).unwrap();
            if nested {
                value["jobs"][0]["unknown"] = true.into();
            } else {
                value["unknown"] = true.into();
            }
            std::fs::write(&path, serde_json::to_vec(&value).unwrap()).unwrap();
            assert!(config(Some(&path), Scenario::Clear).is_err());
        }
    }

    #[test]
    fn serialization_and_newline_io_failures_preserve_budget_and_no_pass() {
        #[derive(PartialEq)]
        struct State {
            value: u8,
            refuse: bool,
        }
        impl serde::Serialize for State {
            fn serialize<S: serde::Serializer>(
                &self,
                s: S,
            ) -> std::result::Result<S::Ok, S::Error> {
                if self.refuse {
                    Err(serde::ser::Error::custom("state refused"))
                } else {
                    s.serialize_u8(self.value)
                }
            }
        }
        let valid = State {
            value: 0,
            refuse: false,
        };
        let refused = State {
            value: 1,
            refuse: true,
        };
        let root = tempfile::tempdir().unwrap();
        let mut budget = MAX_TRACE_BYTES;
        assert!(write_row(&mut Vec::new(), &refused, &mut budget).is_err());
        assert_eq!(budget, MAX_TRACE_BYTES);
        let mut row_only = std::io::Cursor::new([0u8; 10]);
        assert!(write_row(&mut row_only, &json!({"step":1}), &mut budget).is_err());
        assert_eq!(row_only.into_inner(), *b"{\"step\":1}");
        assert_eq!(budget, MAX_TRACE_BYTES);
        for (expected, actual) in [(&valid, &refused), (&refused, &valid)] {
            assert!(verify_reset_frame(root.path(), 1, expected, actual).is_err());
            assert!(!root.path().join("difference.json").exists());
            assert!(!root.path().join("result.json").exists());
        }
    }
}
