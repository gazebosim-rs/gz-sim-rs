// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded route execution, exact reset comparison and existing gzweb archives.
use crate::command_replay::compare_frame;
use crate::warehouse_navigation::{Course, DURATION_MS, Frame, Routes, Scenario, WORLD};
use std::{
    fs::File,
    io::{BufWriter, Read, Write},
    path::Path,
    time::Duration,
};

pub type Result<T> = crate::warehouse_run::Result<T>;
const MAX_ROUTE_BYTES: u64 = 1024 * 1024;
const MAX_TRACE_BYTES: u64 = 128 * 1024 * 1024;
const MAX_ROW_BYTES: usize = 64 * 1024;

/// Decode and validate the entire route document before simulation or output creation.
pub fn routes(path: Option<&Path>) -> Result<Routes> {
    let routes = if let Some(path) = path {
        let mut bytes = Vec::new();
        File::open(path)?
            .take(MAX_ROUTE_BYTES + 1)
            .read_to_end(&mut bytes)?;
        if bytes.len() as u64 > MAX_ROUTE_BYTES {
            return Err("route document exceeds one MiB".into());
        }
        serde_json::from_slice(&bytes)?
    } else {
        Routes::default()
    };
    routes.validate()?;
    Ok(routes)
}

fn write_row(
    writer: &mut impl Write,
    value: &impl serde::Serialize,
    remaining: &mut u64,
) -> Result<()> {
    let row = serde_json::to_vec(value)?;
    let count = row.len() as u64 + 1;
    if row.len() >= MAX_ROW_BYTES || count > *remaining {
        return Err("navigation trace exceeds bounded size".into());
    }
    writer.write_all(&row)?;
    writer.write_all(b"\n")?;
    *remaining -= count;
    Ok(())
}

fn verify_reset_frame(output: &Path, step: u64, expected: &Frame, actual: &Frame) -> Result<()> {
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
    Err(format!("navigation reset diverged at step {step}").into())
}

/// Complete both epochs with different caller batching, retaining every control step.
/// Existing output directories are never overwritten. Any failure leaves no pass file.
pub fn run(output: &Path, scenario: Scenario, routes: &Routes) -> Result<()> {
    routes.validate()?;
    bevy_tasks::ComputeTaskPool::get_or_init(|| {
        bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
    });
    let sdf = sdformat::load_str(WORLD, "warehouse_navigation.sdf", &sdformat::NoResources)?;
    let mut course = Course::new(scenario, routes.clone())?;
    std::fs::create_dir(output)?;
    std::fs::write(output.join("world.sdf"), WORLD)?;
    std::fs::write(output.join("scenario.json"), serde_json::to_vec(&scenario)?)?;
    std::fs::write(
        output.join("routes.json"),
        serde_json::to_vec_pretty(routes)?,
    )?;
    let visuals = crate::ArchiveVisuals::new(&course.simulation)?.with_viewer_lighting(true);
    let mut baseline: Vec<Frame> = Vec::new();
    for epoch in 0..2 {
        let mut observations = Vec::new();
        let mut trace = BufWriter::new(File::create_new(
            output.join(format!("observations-{epoch}.jsonl")),
        )?);
        let mut applied = BufWriter::new(File::create_new(
            output.join(format!("applied-{epoch}.jsonl")),
        )?);
        let (mut trace_budget, mut applied_budget) = (MAX_TRACE_BYTES, MAX_TRACE_BYTES);
        let mut frames = vec![visuals.frame(&course.simulation, &sdf, "default", 1)?];
        let batch = if epoch == 0 { 1 } else { 17 };
        let mut step = 0;
        while step < DURATION_MS {
            for _ in 0..batch {
                if step == DURATION_MS {
                    break;
                }
                let frame = course.advance()?;
                write_row(&mut trace, &frame, &mut trace_budget)?;
                write_row(
                    &mut applied,
                    &serde_json::json!({
                        "step":step,
                        "requested_velocity":frame.robots.iter().map(|robot|robot.requested_velocity).collect::<Vec<_>>(),
                        "effective_velocity":frame.robots.iter().map(|robot|robot.effective_velocity).collect::<Vec<_>>()
                    }),
                    &mut applied_budget,
                )?;
                if epoch == 1 {
                    verify_reset_frame(output, step + 1, &baseline[step as usize], &frame)?;
                }
                observations.push(frame);
                step += 1;
                if step % 20 == 0 || step == DURATION_MS {
                    frames.push(visuals.frame(
                        &course.simulation,
                        &sdf,
                        "default",
                        frames.len() as u64 + 1,
                    )?);
                }
            }
        }
        crate::warehouse_navigation::validate(&observations, scenario, routes)?;
        if epoch == 0 {
            baseline = observations;
        }
        trace.flush()?;
        applied.flush()?;
        crate::export_archive_at(
            &output.join(format!("epoch-{epoch}")),
            visuals.files(),
            course.simulation.epoch(),
            Duration::ZERO,
            frames,
        )?;
        if epoch == 0 {
            course.reset()?;
        }
    }
    let final_frame = baseline.last().ok_or("empty navigation trace")?;
    let result = serde_json::json!({
        "passed":true,"scenario":scenario,"epochs":2,"steps_per_epoch":DURATION_MS,
        "reset_observations_equal":true,"final_observation":final_frame
    });
    std::fs::write(
        output.join("result.json"),
        serde_json::to_vec_pretty(&result)?,
    )?;
    println!("{result}");
    Ok(())
}

/// Compare full navigation traces with the same first-field diagnostic as v2.3.
pub fn compare(expected: &Path, actual: &Path) -> Result<Option<serde_json::Value>> {
    crate::warehouse_run::compare_bounded(expected, actual, DURATION_MS, MAX_TRACE_BYTES)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn route_files_are_bounded_and_strictly_admitted() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("routes.json");
        let default = routes(None).unwrap();
        let value = serde_json::to_value(&default).unwrap();
        std::fs::write(&path, serde_json::to_vec(&default).unwrap()).unwrap();
        assert_eq!(
            serde_json::to_value(routes(Some(&path)).unwrap()).unwrap(),
            value
        );
        for invalid in [b"{}".to_vec(), vec![b' '; MAX_ROUTE_BYTES as usize + 1]] {
            std::fs::write(&path, invalid).unwrap();
            assert!(routes(Some(&path)).is_err());
        }
        let mut unknown = value;
        unknown["unrecognized"] = true.into();
        std::fs::write(&path, serde_json::to_vec(&unknown).unwrap()).unwrap();
        assert!(routes(Some(&path)).is_err());
        assert!(routes(Some(&root.path().join("missing"))).is_err());
    }

    #[test]
    fn trace_writer_rejects_size_and_io_failures() {
        let value = serde_json::json!({"step":1});
        let mut writer = Vec::new();
        let mut budget = 11;
        write_row(&mut writer, &value, &mut budget).unwrap();
        assert_eq!(writer, b"{\"step\":1}\n");
        assert_eq!(budget, 0);
        assert!(write_row(&mut writer, &value, &mut budget).is_err());
        let mut budget = MAX_TRACE_BYTES;
        assert!(write_row(&mut writer, &"x".repeat(MAX_ROW_BYTES), &mut budget).is_err());
        let mut full = std::io::Cursor::new([0_u8; 0]);
        assert!(write_row(&mut full, &value, &mut budget).is_err());
    }

    #[test]
    fn navigation_compare_accepts_longer_traces_but_keeps_a_finite_limit() {
        let dir = tempfile::tempdir().unwrap();
        let a = dir.path().join("a");
        let b = dir.path().join("b");
        let rows = (1..=DURATION_MS)
            .map(|step| format!("{{\"step\":{step}}}\n"))
            .collect::<String>();
        std::fs::write(&a, &rows).unwrap();
        std::fs::write(&b, &rows).unwrap();
        assert!(compare(&a, &b).unwrap().is_none());
        assert!(crate::warehouse_run::compare(&a, &b).is_err());
        std::fs::write(&a, format!("{rows}{{\"step\":{}}}\n", DURATION_MS + 1)).unwrap();
        std::fs::write(&b, std::fs::read(&a).unwrap()).unwrap();
        assert!(compare(&a, &b).is_err());
        std::fs::write(&a, "{\"step\":1,\"robots\":[{\"waypoint\":2}]}\n").unwrap();
        std::fs::write(&b, "{\"step\":1,\"robots\":[{\"waypoint\":3}]}\n").unwrap();
        let changed = compare(&a, &b).unwrap().unwrap();
        assert_eq!(changed["step"], 1);
        assert!(changed["path"].as_str().unwrap().contains("waypoint"));
    }

    #[test]
    fn comparison_propagates_actual_trace_open_and_read_errors() {
        let root = tempfile::tempdir().unwrap();
        let expected = root.path().join("expected.jsonl");
        let original = b"{\"step\":1}\n";
        std::fs::write(&expected, original).unwrap();
        let missing = root.path().join("missing.jsonl");
        let error = compare(&expected, &missing).unwrap_err();
        assert_eq!(
            error.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::NotFound
        );
        assert!(!missing.exists());
        // On Unix the directory opens, then fails while reading the first frame.
        #[cfg(unix)]
        {
            let error = compare(&expected, root.path()).unwrap_err();
            assert_eq!(
                error.downcast_ref::<std::io::Error>().unwrap().kind(),
                std::io::ErrorKind::IsADirectory
            );
        }
        assert_eq!(std::fs::read(&expected).unwrap(), original);
    }

    #[test]
    fn reset_mismatch_preserves_first_field_without_a_success_record() {
        let root = tempfile::tempdir().unwrap();
        let expected = Frame {
            step: 7,
            obstacle_position_m: [1.4, -1.5, -2.0],
            robots: Vec::new(),
        };
        verify_reset_frame(root.path(), 7, &expected, &expected).unwrap();
        assert!(!root.path().join("difference.json").exists());
        let mut actual = expected.clone();
        actual.obstacle_position_m[2] = 0.5;
        let error = verify_reset_frame(root.path(), 7, &expected, &actual).unwrap_err();
        assert_eq!(error.to_string(), "navigation reset diverged at step 7");
        let diagnostic: serde_json::Value =
            serde_json::from_slice(&std::fs::read(root.path().join("difference.json")).unwrap())
                .unwrap();
        assert_eq!(diagnostic["step"], 7);
        assert_eq!(diagnostic["path"], "/obstacle_position_m/2");
        assert_eq!(diagnostic["expected"], -2.0);
        assert_eq!(diagnostic["actual"], 0.5);
        assert!(!root.path().join("result.json").exists());
        let missing = root.path().join("missing");
        let error = verify_reset_frame(&missing, 7, &expected, &actual).unwrap_err();
        assert_eq!(
            error.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::NotFound
        );
        assert!(!missing.exists());
    }

    #[test]
    fn semantic_routes_and_input_read_failures_are_rejected_before_output() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("routes.json");
        let mut invalid = Routes::default();
        invalid.robots.clear();
        std::fs::write(&path, serde_json::to_vec(&invalid).unwrap()).unwrap();
        assert!(
            routes(Some(&path))
                .unwrap_err()
                .to_string()
                .contains("two routes")
        );
        let output = root.path().join("never-created");
        assert!(run(&output, Scenario::Clear, &invalid).is_err());
        assert!(!output.exists());
        // A directory may open read-only on Unix but cannot supply a JSON file.
        assert!(routes(Some(root.path())).is_err());
    }

    #[test]
    fn trace_writer_propagates_serialization_and_final_newline_failure() {
        struct RefuseSerialization;
        impl serde::Serialize for RefuseSerialization {
            fn serialize<S: serde::Serializer>(
                &self,
                _: S,
            ) -> std::result::Result<S::Ok, S::Error> {
                Err(serde::ser::Error::custom("trace serialization refused"))
            }
        }
        let mut output = Vec::new();
        let mut budget = 32;
        assert!(
            write_row(&mut output, &RefuseSerialization, &mut budget)
                .unwrap_err()
                .to_string()
                .contains("trace serialization refused")
        );
        assert!(output.is_empty());
        assert_eq!(budget, 32);
        let value = serde_json::json!({"step":1});
        let mut row_only = std::io::Cursor::new([0_u8; 10]);
        let error = write_row(&mut row_only, &value, &mut budget).unwrap_err();
        assert_eq!(
            error.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::WriteZero
        );
        assert_eq!(row_only.into_inner(), *b"{\"step\":1}");
        assert_eq!(budget, 32);
    }
}
