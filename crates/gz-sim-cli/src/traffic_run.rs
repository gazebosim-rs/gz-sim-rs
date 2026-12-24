// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Shared-aisle recordings, physical validation and exact same-build reset comparison.
use crate::command_replay::compare_frame;
use crate::warehouse_traffic::{Course, DURATION_MS, Frame, Scenario, WORLD};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
    time::Duration,
};
pub type Result<T> = crate::warehouse_run::Result<T>;
const MAX_TRACE_BYTES: u64 = 256 * 1024 * 1024;
const MAX_ROW_BYTES: usize = 64 * 1024;

fn prepare_output(output: &Path, scenario: Scenario) -> Result<()> {
    std::fs::create_dir(output)?;
    std::fs::write(output.join("world.sdf"), WORLD)?;
    std::fs::write(output.join("scenario.json"), serde_json::to_vec(&scenario)?)?;
    Ok(())
}

fn write_row(
    writer: &mut impl Write,
    value: &impl serde::Serialize,
    remaining: &mut u64,
) -> Result<()> {
    let row = serde_json::to_vec(value)?;
    let count = row.len() as u64 + 1;
    if row.len() >= MAX_ROW_BYTES || count > *remaining {
        return Err("traffic trace exceeds bounded size".into());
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
    Err(format!("traffic reset diverged at step {step}").into())
}

/// Complete both epochs with different caller batching, retaining every control step.
/// Existing output directories are never overwritten. Any failure leaves no pass file.
pub fn run(output: &Path, scenario: Scenario) -> Result<()> {
    bevy_tasks::ComputeTaskPool::get_or_init(|| {
        bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
    });
    let sdf = sdformat::load_str(WORLD, "warehouse_traffic.sdf", &sdformat::NoResources)?;
    prepare_output(output, scenario)?;
    let mut course = Course::new(scenario)?;
    let visuals = crate::ArchiveVisuals::new(course.simulation())?.with_viewer_lighting(true);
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
        let mut frames = vec![visuals.frame(course.simulation(), &sdf, "default", 1)?];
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
                        "reservation":frame.reservation,"occupancy":frame.occupancy,"yielded":frame.yielded,
                        "requested_velocity":frame.navigation.robots.iter().map(|robot|robot.requested_velocity).collect::<Vec<_>>(),
                        "effective_velocity":frame.navigation.robots.iter().map(|robot|robot.effective_velocity).collect::<Vec<_>>()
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
                        course.simulation(),
                        &sdf,
                        "default",
                        frames.len() as u64 + 1,
                    )?);
                }
            }
        }
        crate::warehouse_traffic::validate(&observations, scenario)?;
        if epoch == 0 {
            baseline = observations;
        }
        trace.flush()?;
        applied.flush()?;
        crate::export_archive_at(
            &output.join(format!("epoch-{epoch}")),
            visuals.files(),
            course.simulation().epoch(),
            Duration::ZERO,
            frames,
        )?;
        if epoch == 0 {
            course.reset()?;
        }
    }
    let final_frame = baseline.last().ok_or("empty traffic trace")?;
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

/// Compare traffic traces using the bounded streaming, first-field diagnostic.
pub fn compare(expected: &Path, actual: &Path) -> Result<Option<serde_json::Value>> {
    crate::warehouse_run::compare_bounded(expected, actual, DURATION_MS, MAX_TRACE_BYTES)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn output_is_exclusive_and_failed_initialization_has_no_success_record() {
        let root = tempfile::tempdir().unwrap();
        let output = root.path().join("mission");
        prepare_output(&output, Scenario::Temporary).unwrap();
        assert_eq!(
            std::fs::read_to_string(output.join("world.sdf")).unwrap(),
            WORLD
        );
        assert_eq!(
            std::fs::read_to_string(output.join("scenario.json")).unwrap(),
            "\"temporary\""
        );
        assert!(prepare_output(&output, Scenario::Clear).is_err());
        assert!(!output.join("result.json").exists());
        assert_eq!(
            std::fs::read_to_string(output.join("scenario.json")).unwrap(),
            "\"temporary\""
        );
        assert!(prepare_output(&root.path().join("missing/child"), Scenario::Clear).is_err());
    }

    #[test]
    fn writer_enforces_row_and_total_bounds_and_preserves_budget_on_io_failure() {
        let row = json!({"step":1});
        let mut bytes = Vec::new();
        let mut budget = 11;
        write_row(&mut bytes, &row, &mut budget).unwrap();
        assert_eq!(bytes, b"{\"step\":1}\n");
        assert_eq!(budget, 0);
        assert!(write_row(&mut bytes, &row, &mut budget).is_err());
        budget = MAX_TRACE_BYTES;
        assert!(write_row(&mut bytes, &"x".repeat(MAX_ROW_BYTES), &mut budget).is_err());
        let mut full = std::io::Cursor::new([0_u8; 0]);
        assert!(write_row(&mut full, &row, &mut budget).is_err());
        let mut row_only = std::io::Cursor::new([0_u8; 10]);
        assert!(write_row(&mut row_only, &row, &mut budget).is_err());
        assert_eq!(row_only.into_inner(), *b"{\"step\":1}");
        assert_eq!(budget, MAX_TRACE_BYTES);
        struct Refuse;
        impl serde::Serialize for Refuse {
            fn serialize<S: serde::Serializer>(
                &self,
                _: S,
            ) -> std::result::Result<S::Ok, S::Error> {
                Err(serde::ser::Error::custom("refused"))
            }
        }
        assert!(write_row(&mut bytes, &Refuse, &mut budget).is_err());
        assert_eq!(budget, MAX_TRACE_BYTES);
    }

    #[test]
    fn reset_diagnostics_name_the_first_coordination_difference_and_never_pass() {
        let root = tempfile::tempdir().unwrap();
        let expected = json!({"step":7,"reservation":0,"yielded":[false,true]});
        let actual = json!({"step":7,"reservation":1,"yielded":[true,false]});
        verify_reset_frame(root.path(), 7, &expected, &expected).unwrap();
        assert!(!root.path().join("difference.json").exists());
        assert!(verify_reset_frame(root.path(), 7, &expected, &actual).is_err());
        let diagnostic: serde_json::Value =
            serde_json::from_slice(&std::fs::read(root.path().join("difference.json")).unwrap())
                .unwrap();
        assert_eq!(diagnostic["step"], 7);
        assert_eq!(diagnostic["path"], "/reservation");
        assert_eq!(diagnostic["expected"], 0);
        assert_eq!(diagnostic["actual"], 1);
        assert!(!root.path().join("result.json").exists());
        assert!(verify_reset_frame(&root.path().join("missing"), 7, &expected, &actual).is_err());
    }

    #[test]
    fn physical_frame_reset_mismatch_retains_exact_reservation_diagnostic() {
        let root = tempfile::tempdir().unwrap();
        let mut course = Course::new(Scenario::Clear).unwrap();
        let expected = course.advance().unwrap();
        let mut actual = expected.clone();
        actual.reservation = Some(1);
        let error = verify_reset_frame(root.path(), expected.step, &expected, &actual).unwrap_err();
        assert_eq!(error.to_string(), "traffic reset diverged at step 1");
        let diagnostic: serde_json::Value =
            serde_json::from_slice(&std::fs::read(root.path().join("difference.json")).unwrap())
                .unwrap();
        assert_eq!(diagnostic["step"], 1);
        assert_eq!(diagnostic["path"], "/reservation");
        assert_eq!(diagnostic["expected"], 0);
        assert_eq!(diagnostic["actual"], 1);
        assert!(!root.path().join("result.json").exists());
        let absent = root.path().join("absent");
        let error = verify_reset_frame(&absent, expected.step, &expected, &actual).unwrap_err();
        assert_eq!(
            error.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::NotFound
        );
        assert!(!absent.exists());
    }

    #[test]
    fn reset_diagnostic_refuses_unserializable_expected_or_actual_state() {
        #[derive(PartialEq)]
        struct State {
            value: u8,
            refuse: bool,
        }
        impl serde::Serialize for State {
            fn serialize<S: serde::Serializer>(
                &self,
                serializer: S,
            ) -> std::result::Result<S::Ok, S::Error> {
                if self.refuse {
                    Err(serde::ser::Error::custom("state serialization refused"))
                } else {
                    serializer.serialize_u8(self.value)
                }
            }
        }
        let root = tempfile::tempdir().unwrap();
        let valid = State {
            value: 0,
            refuse: false,
        };
        let refused = State {
            value: 1,
            refuse: true,
        };
        for (expected, actual) in [(&refused, &valid), (&valid, &refused)] {
            let error = verify_reset_frame(root.path(), 1, expected, actual).unwrap_err();
            assert!(error.to_string().contains("state serialization refused"));
            assert!(error.downcast_ref::<serde_json::Error>().is_some());
            assert!(!root.path().join("difference.json").exists());
            assert!(!root.path().join("result.json").exists());
        }
    }

    #[test]
    fn traffic_comparison_is_streamed_bounded_and_rejects_bad_inputs() {
        let root = tempfile::tempdir().unwrap();
        let a = root.path().join("a");
        let b = root.path().join("b");
        let rows = (1..=DURATION_MS)
            .map(|step| format!("{{\"step\":{step}}}\n"))
            .collect::<String>();
        std::fs::write(&a, &rows).unwrap();
        std::fs::write(&b, &rows).unwrap();
        assert!(compare(&a, &b).unwrap().is_none());
        assert!(crate::navigation_run::compare(&a, &b).is_err());
        let too_long = format!("{rows}{{\"step\":{}}}\n", DURATION_MS + 1);
        std::fs::write(&a, &too_long).unwrap();
        std::fs::write(&b, &too_long).unwrap();
        assert!(compare(&a, &b).is_err());
        std::fs::write(&a, "{\"step\":1,\"reservation\":0}\n").unwrap();
        std::fs::write(&b, "{\"step\":1,\"reservation\":1}\n").unwrap();
        assert_eq!(compare(&a, &b).unwrap().unwrap()["path"], "/reservation");
        for contents in ["", "not JSON\n", "{\"step\":2}\n"] {
            std::fs::write(&b, contents).unwrap();
            assert!(compare(&b, &b).is_err());
        }
        assert!(compare(&root.path().join("missing"), &a).is_err());
        assert!(compare(&a, &root.path().join("missing")).is_err());
        assert!(compare(&a, root.path()).is_err());
    }
}
