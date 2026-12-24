// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded mission recording and exact reset comparison using existing gzweb archives.
use crate::command_replay::{CommandEvent, Timeline, compare_frame};
use crate::warehouse::{BLOCKED_WORLD, Course, WORLD};
use std::{
    error::Error,
    fs::File,
    io::{BufRead, BufReader, BufWriter, Read, Write},
    path::Path,
    time::Duration,
};

pub type Result<T> = std::result::Result<T, Box<dyn Error>>;
const MAX_TRACE_BYTES: u64 = 64 * 1024 * 1024;
const MAX_LINE_BYTES: usize = 64 * 1024;

/// Inputs are admitted completely before creating an output directory or stepping.
pub fn commands(path: Option<&Path>) -> Result<Timeline> {
    if let Some(path) = path {
        let mut bytes = Vec::new();
        File::open(path)?
            .take(1024 * 1024 + 1)
            .read_to_end(&mut bytes)?;
        Ok(Timeline::from_json_bytes(&bytes)?)
    } else {
        Ok(Timeline::new(
            2,
            12000,
            (0..2)
                .map(|robot| CommandEvent {
                    step: 0,
                    robot,
                    velocity: [0.35, 0.0],
                })
                .collect(),
        )?)
    }
}

/// Run twice from the same initial state. Different batching cannot alter step inputs.
/// Output directories are exclusive; a failure preserves partial output without a pass file.
pub fn run(output: &Path, timeline: &Timeline, blocked: bool) -> Result<()> {
    if timeline.robot_count() != 2 {
        return Err("this warehouse fixture requires exactly two robots".into());
    }
    bevy_tasks::ComputeTaskPool::get_or_init(|| {
        bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
    });
    let xml = if blocked { BLOCKED_WORLD } else { WORLD };
    let sdf = sdformat::load_str(xml, "warehouse.sdf", &sdformat::NoResources)?;
    let mut course = Course::new(xml)?;
    std::fs::create_dir(output)?;
    std::fs::write(output.join("world.sdf"), xml)?;
    std::fs::write(
        output.join("commands.json"),
        serde_json::to_vec_pretty(timeline)?,
    )?;
    let visuals = crate::ArchiveVisuals::new(&course.simulation)?.with_viewer_lighting(true);
    let mut baseline: Vec<crate::warehouse::Frame> = Vec::new();
    for epoch in 0..2 {
        let mut cursor = timeline.cursor();
        let mut observations = Vec::new();
        let mut trace = BufWriter::new(File::create_new(
            output.join(format!("observations-{epoch}.jsonl")),
        )?);
        let mut applied = BufWriter::new(File::create_new(
            output.join(format!("applied-{epoch}.jsonl")),
        )?);
        let mut frames = vec![visuals.frame(&course.simulation, &sdf, "default", 1)?];
        let batch = if epoch == 0 { 1 } else { 17 };
        let mut step = 0;
        while step < timeline.duration_steps() {
            for _ in 0..batch {
                if step == timeline.duration_steps() {
                    break;
                }
                let requested = cursor.advance(step)?;
                let frame = course.advance(requested)?;
                let value = serde_json::to_value(&frame)?;
                serde_json::to_writer(&mut trace, &value)?;
                writeln!(trace)?;
                // Record every applied step, including held commands, so no input is inferred later.
                serde_json::to_writer(
                    &mut applied,
                    &serde_json::json!({"step":step,"requested_velocity":requested,"effective_velocity":frame.robots.iter().map(|robot|robot.effective_velocity).collect::<Vec<_>>()}),
                )?;
                writeln!(applied)?;
                if epoch == 1 && baseline[step as usize] != frame {
                    let difference = compare_frame(
                        step + 1,
                        &serde_json::to_value(&baseline[step as usize])?,
                        &value,
                    );
                    std::fs::write(
                        output.join("difference.json"),
                        serde_json::to_vec_pretty(&difference)?,
                    )?;
                    return Err(format!("reset diverged at simulation step {}", step + 1).into());
                }
                observations.push(frame);
                step += 1;
                if step % 20 == 0 || step == timeline.duration_steps() {
                    frames.push(visuals.frame(
                        &course.simulation,
                        &sdf,
                        "default",
                        frames.len() as u64 + 1,
                    )?);
                }
            }
        }
        crate::warehouse::validate(&observations, blocked)?;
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
    let final_frame = baseline.last().ok_or("empty mission")?;
    let result = serde_json::json!({"passed":true,"epochs":2,"steps_per_epoch":timeline.duration_steps(),"blocked_fixture":blocked,"reset_observations_equal":true,"final_observation":final_frame});
    std::fs::write(
        output.join("result.json"),
        serde_json::to_vec_pretty(&result)?,
    )?;
    println!("{result}");
    Ok(())
}

fn next_frame(reader: &mut impl BufRead, remaining: &mut u64) -> Result<Option<serde_json::Value>> {
    let mut bytes = Vec::new();
    reader
        .take((MAX_LINE_BYTES + 1) as u64)
        .read_until(b'\n', &mut bytes)?;
    if bytes.is_empty() {
        return Ok(None);
    }
    if bytes.len() > MAX_LINE_BYTES || bytes.len() as u64 > *remaining {
        return Err("trace exceeds bounded size".into());
    }
    *remaining -= bytes.len() as u64;
    Ok(Some(serde_json::from_slice(&bytes)?))
}

/// Compare ordered JSONL frames without loading either full trace into memory.
/// Returns the first changed field, including missing/extra frames. Invalid files fail.
pub fn compare(expected: &Path, actual: &Path) -> Result<Option<serde_json::Value>> {
    compare_bounded(expected, actual, 20000, MAX_TRACE_BYTES)
}

pub(crate) fn compare_bounded(
    expected: &Path,
    actual: &Path,
    max_frames: u64,
    max_bytes: u64,
) -> Result<Option<serde_json::Value>> {
    let mut expected = BufReader::new(File::open(expected)?);
    let mut actual = BufReader::new(File::open(actual)?);
    let (mut left_budget, mut right_budget) = (max_bytes, max_bytes);
    for index in 0..=max_frames {
        let left = next_frame(&mut expected, &mut left_budget)?;
        let right = next_frame(&mut actual, &mut right_budget)?;
        for frame in [&left, &right].into_iter().flatten() {
            if frame.get("step").and_then(|v| v.as_u64()) != Some(index + 1) {
                return Err("trace steps must be consecutive starting at one".into());
            }
        }
        match (left, right) {
            (None, None) if index > 0 => return Ok(None),
            (None, None) => return Err("empty mission trace".into()),
            (Some(a), Some(b)) if index < max_frames => {
                let step = index + 1;
                if let Some(difference) = compare_frame(step, &a, &b) {
                    return Ok(Some(serde_json::to_value(difference)?));
                }
            }
            (left, right) if index < max_frames => {
                return Ok(Some(
                    serde_json::json!({"step":index+1,"path":"","expected":left,"actual":right}),
                ));
            }
            _ => return Err(format!("trace exceeds {max_frames} frames").into()),
        }
    }
    unreachable!("bounded loop returns on final iteration")
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn comparisons_find_changed_fields_and_missing_frames_and_reject_invalid_input() {
        let root = tempfile::tempdir().unwrap();
        let a = root.path().join("a");
        let b = root.path().join("b");
        std::fs::write(&a, "{\"step\":1,\"x\":1}\n").unwrap();
        std::fs::write(&b, "{\"step\":1,\"x\":1}\n").unwrap();
        assert!(compare(&a, &b).unwrap().is_none());
        std::fs::write(&b, "{\"step\":1,\"x\":2}\n").unwrap();
        assert!(compare(&a, &b).unwrap().is_some());
        std::fs::write(&b, "").unwrap();
        assert!(compare(&a, &b).unwrap().is_some());
        std::fs::write(&b, "{\"step\":3}\n").unwrap();
        assert!(compare(&a, &b).is_err());
        std::fs::write(&b, "not JSON\n").unwrap();
        assert!(compare(&a, &b).is_err());
        assert!(compare(&root.path().join("missing"), &b).is_err());
        std::fs::write(&a, "").unwrap();
        std::fs::write(&b, "").unwrap();
        assert!(compare(&a, &b).is_err());
        std::fs::write(&b, "{\"step\":999}\n").unwrap();
        assert!(compare(&a, &b).is_err());
        std::fs::write(&b, "42\n").unwrap();
        assert!(compare(&a, &b).is_err());
        let mut input = std::io::Cursor::new(vec![b'x'; MAX_LINE_BYTES + 1]);
        let mut budget = MAX_TRACE_BYTES;
        assert!(next_frame(&mut input, &mut budget).is_err());
        let mut input = std::io::Cursor::new(b"{}\n");
        assert!(next_frame(&mut input, &mut 1).is_err());
    }
    #[test]
    fn incomplete_or_wrong_roster_missions_cannot_write_success() {
        let root = tempfile::tempdir().unwrap();
        let short = Timeline::new(2, 1, vec![]).unwrap();
        let output = root.path().join("incomplete");
        assert!(run(&output, &short, false).is_err());
        assert!(!output.join("result.json").exists());
        let wrong = Timeline::new(3, 1, vec![]).unwrap();
        assert!(run(&root.path().join("wrong"), &wrong, false).is_err());
        assert!(!root.path().join("wrong").exists());
    }
    #[test]
    fn command_files_are_bounded_and_default_is_repeatable() {
        assert_eq!(commands(None).unwrap().robot_count(), 2);
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("commands");
        let timeline = commands(None).unwrap();
        std::fs::write(&path, serde_json::to_vec(&timeline).unwrap()).unwrap();
        assert_eq!(commands(Some(&path)).unwrap().duration_steps(), 12000);
        std::fs::write(&path, vec![b' '; 1024 * 1024 + 1]).unwrap();
        assert!(commands(Some(&path)).is_err());
        assert!(commands(Some(&root.path().join("absent"))).is_err());
    }
}
