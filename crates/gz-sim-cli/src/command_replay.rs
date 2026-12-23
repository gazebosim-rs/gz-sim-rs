// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded, simulation-step inputs and exact observation comparison for local missions.
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{collections::BTreeSet, error::Error, fmt, ops::Range};

pub const STEP_NANOS: u64 = 1_000_000;
pub const MAX_STEPS: u64 = 20_000;
pub const MAX_EVENTS: usize = 4096;
pub const MAX_LOG_BYTES: usize = 1024 * 1024;

/// Applied immediately before the zero-based simulation step. Commands hold until changed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CommandEvent {
    pub step: u64,
    pub robot: usize,
    /// Forward metres/second and yaw radians/second, subordinate to the sensor guard.
    pub velocity: [f64; 2],
}

/// Validated immutable input log; serialization preserves its execution contract.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawTimeline")]
pub struct Timeline {
    schema_version: u32,
    step_nanos: u64,
    robot_count: usize,
    duration_steps: u64,
    events: Vec<CommandEvent>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawTimeline {
    schema_version: u32,
    step_nanos: u64,
    robot_count: usize,
    duration_steps: u64,
    events: Vec<CommandEvent>,
}

/// Admission and sequencing errors never consume a command or advance a cursor.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReplayError {
    Schema,
    StepDuration,
    RobotCount,
    Duration,
    EventLimit,
    EventStep(usize),
    EventRobot(usize),
    EventVelocity(usize),
    EventOrder(usize),
    DuplicateEvent(usize),
    InputLimit,
    Json(String),
    Sequence { expected: u64, actual: u64 },
    Finished,
}
impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Schema => f.write_str("command schema_version must be 1"),
            Self::StepDuration => f.write_str("command step_nanos must be 1000000"),
            Self::RobotCount => f.write_str("command robot_count must be 2..=4"),
            Self::Duration => f.write_str("command duration_steps must be 1..=20000"),
            Self::EventLimit => f.write_str("command log exceeds 4096 events"),
            Self::EventStep(i) => write!(f, "event {i} is outside the simulation duration"),
            Self::EventRobot(i) => write!(f, "event {i} addresses an absent robot"),
            Self::EventVelocity(i) => write!(f, "event {i} is outside finite forward/yaw bounds"),
            Self::EventOrder(i) => write!(f, "event {i} precedes an earlier event step"),
            Self::DuplicateEvent(i) => write!(f, "event {i} repeats a robot at the same step"),
            Self::InputLimit => f.write_str("command JSON exceeds 1 MiB"),
            Self::Json(message) => write!(f, "invalid command JSON: {message}"),
            Self::Sequence { expected, actual } => {
                write!(f, "expected command step {expected}, received {actual}")
            }
            Self::Finished => f.write_str("command timeline is complete"),
        }
    }
}
impl Error for ReplayError {}

impl TryFrom<RawTimeline> for Timeline {
    type Error = ReplayError;
    fn try_from(raw: RawTimeline) -> Result<Self, Self::Error> {
        if raw.schema_version != 1 {
            return Err(ReplayError::Schema);
        }
        if raw.step_nanos != STEP_NANOS {
            return Err(ReplayError::StepDuration);
        }
        Self::new(raw.robot_count, raw.duration_steps, raw.events)
    }
}

impl Timeline {
    /// Validates the whole log before any simulation mutation. Same-step events for
    /// different robots are allowed in input order; duplicates are rejected.
    pub fn new(
        robot_count: usize,
        duration_steps: u64,
        events: Vec<CommandEvent>,
    ) -> Result<Self, ReplayError> {
        if !(2..=4).contains(&robot_count) {
            return Err(ReplayError::RobotCount);
        }
        if !(1..=MAX_STEPS).contains(&duration_steps) {
            return Err(ReplayError::Duration);
        }
        if events.len() > MAX_EVENTS {
            return Err(ReplayError::EventLimit);
        }
        let mut previous = 0;
        let mut seen = [false; 4];
        for (index, event) in events.iter().enumerate() {
            if event.step >= duration_steps {
                return Err(ReplayError::EventStep(index));
            }
            if event.robot >= robot_count {
                return Err(ReplayError::EventRobot(index));
            }
            if !event.velocity.iter().all(|v| v.is_finite())
                || !(0.0..=0.4).contains(&event.velocity[0])
                || event.velocity[1].abs() > 0.4
            {
                return Err(ReplayError::EventVelocity(index));
            }
            if event.step < previous {
                return Err(ReplayError::EventOrder(index));
            }
            if event.step > previous {
                seen.fill(false);
            }
            if seen[event.robot] {
                return Err(ReplayError::DuplicateEvent(index));
            }
            seen[event.robot] = true;
            previous = event.step;
        }
        Ok(Self {
            schema_version: 1,
            step_nanos: STEP_NANOS,
            robot_count,
            duration_steps,
            events,
        })
    }

    /// File callers must cap reads before allocation as well. This rejects oversized
    /// in-memory input and uses serde's normal JSON nesting limit.
    pub fn from_json_bytes(bytes: &[u8]) -> Result<Self, ReplayError> {
        if bytes.len() > MAX_LOG_BYTES {
            return Err(ReplayError::InputLimit);
        }
        serde_json::from_slice(bytes).map_err(|error| ReplayError::Json(error.to_string()))
    }

    pub fn robot_count(&self) -> usize {
        self.robot_count
    }

    pub fn duration_steps(&self) -> u64 {
        self.duration_steps
    }

    pub fn events(&self) -> &[CommandEvent] {
        &self.events
    }

    pub fn cursor(&self) -> Cursor<'_> {
        Cursor {
            timeline: self,
            next_step: 0,
            next_event: 0,
            commands: vec![[0.0; 2]; self.robot_count],
            applied: 0..0,
        }
    }
}

/// No wall clock or playback-rate state: callers may pause between advances freely.
/// Reset this cursor together with the simulation, before repeating step zero.
pub struct Cursor<'a> {
    timeline: &'a Timeline,
    next_step: u64,
    next_event: usize,
    commands: Vec<[f64; 2]>,
    applied: Range<usize>,
}
impl Cursor<'_> {
    /// Commands requested for this transition, before lidar/mission safety overrides.
    /// Skipped, repeated, and post-duration calls fail without consuming events.
    pub fn advance(&mut self, step: u64) -> Result<&[[f64; 2]], ReplayError> {
        if self.next_step >= self.timeline.duration_steps {
            return Err(ReplayError::Finished);
        }
        if step != self.next_step {
            return Err(ReplayError::Sequence {
                expected: self.next_step,
                actual: step,
            });
        }
        let start = self.next_event;
        while let Some(event) = self.timeline.events.get(self.next_event) {
            if event.step != step {
                break;
            }
            self.commands[event.robot] = event.velocity;
            self.next_event += 1;
        }
        self.applied = start..self.next_event;
        self.next_step += 1;
        Ok(&self.commands)
    }

    /// Events consumed by the most recent successful advance, in original order.
    /// Empty between event steps and after reset. A failed advance leaves this unchanged.
    pub fn applied_events(&self) -> &[CommandEvent] {
        &self.timeline.events[self.applied.clone()]
    }

    pub fn reset(&mut self) {
        self.next_step = 0;
        self.next_event = 0;
        self.commands.fill([0.0; 2]);
        self.applied = 0..0;
    }
}

/// Exact first divergence, with an RFC 6901 JSON pointer relative to the frame.
/// `None` distinguishes a missing member/element from a present JSON null.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Difference {
    pub step: u64,
    pub path: String,
    pub expected: Option<Value>,
    pub actual: Option<Value>,
}

/// Compare one bounded, already parsed frame. Array order and numeric values are
/// exact; object keys are visited lexically for stable diagnostics. The supplied
/// step identifies the transition; differing embedded `step` fields also compare.
pub fn compare_frame(step: u64, expected: &Value, actual: &Value) -> Option<Difference> {
    compare_value(step, String::new(), Some(expected), Some(actual))
}

fn compare_value(
    step: u64,
    path: String,
    expected: Option<&Value>,
    actual: Option<&Value>,
) -> Option<Difference> {
    if expected == actual {
        return None;
    }
    match (expected, actual) {
        (Some(Value::Object(left)), Some(Value::Object(right))) => {
            let keys: BTreeSet<_> = left.keys().chain(right.keys()).collect();
            for key in keys {
                let escaped = key.replace('~', "~0").replace('/', "~1");
                if let Some(difference) = compare_value(
                    step,
                    format!("{path}/{escaped}"),
                    left.get(key),
                    right.get(key),
                ) {
                    return Some(difference);
                }
            }
        }
        (Some(Value::Array(left)), Some(Value::Array(right))) => {
            for index in 0..left.len().max(right.len()) {
                if let Some(difference) = compare_value(
                    step,
                    format!("{path}/{index}"),
                    left.get(index),
                    right.get(index),
                ) {
                    return Some(difference);
                }
            }
        }
        _ => {}
    }
    Some(Difference {
        step,
        path,
        expected: expected.cloned(),
        actual: actual.cloned(),
    })
}

/// Compare records in execution order; callers bound retained trace lengths.
/// Frames produced by the warehouse runner number completed steps from one.
/// For an absent frame use its counterpart's step; for a non-frame value use
/// its one-based record position. This also detects missing trailing records.
pub fn first_difference(expected: &[Value], actual: &[Value]) -> Option<Difference> {
    for index in 0..expected.len().max(actual.len()) {
        let left = expected.get(index);
        let right = actual.get(index);
        let step = left
            .or(right)
            .and_then(|frame| frame.get("step"))
            .and_then(Value::as_u64)
            .unwrap_or(index as u64 + 1);
        if let Some(difference) = compare_value(step, String::new(), left, right) {
            return Some(difference);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn event(step: u64, robot: usize, velocity: [f64; 2]) -> CommandEvent {
        CommandEvent {
            step,
            robot,
            velocity,
        }
    }

    #[test]
    fn commands_hold_and_replay_identically_across_pauses_and_reset() {
        let events = vec![
            event(1, 1, [0.2, -0.4]),
            event(1, 0, [0.4, 0.4]),
            event(3, 0, [0.0, 0.0]),
        ];
        let timeline = Timeline::new(2, 5, events.clone()).unwrap();
        assert_eq!(timeline.robot_count(), 2);
        assert_eq!(timeline.duration_steps(), 5);
        assert_eq!(timeline.events(), events);
        let mut cursor = timeline.cursor();
        assert!(cursor.applied_events().is_empty());
        assert_eq!(cursor.advance(0).unwrap(), [[0.0; 2]; 2]);
        assert!(cursor.applied_events().is_empty());
        assert_eq!(cursor.advance(1).unwrap(), [[0.4, 0.4], [0.2, -0.4]]);
        assert_eq!(cursor.applied_events(), &events[..2]);
        assert_eq!(cursor.advance(2).unwrap(), [[0.4, 0.4], [0.2, -0.4]]);
        assert!(cursor.applied_events().is_empty());
        assert_eq!(cursor.advance(3).unwrap(), [[0.0; 2], [0.2, -0.4]]);
        assert_eq!(cursor.applied_events(), &events[2..]);
        assert_eq!(cursor.advance(4).unwrap(), [[0.0; 2], [0.2, -0.4]]);
        assert_eq!(cursor.advance(5).unwrap_err(), ReplayError::Finished);
        cursor.reset();
        assert!(cursor.applied_events().is_empty());
        let continuous = (0..5)
            .map(|step| cursor.advance(step).unwrap().to_vec())
            .collect::<Vec<_>>();
        cursor.reset();
        let mut manual = Vec::new();
        for chunk in [0..1, 1..3, 3..5] {
            for step in chunk {
                manual.push(cursor.advance(step).unwrap().to_vec());
            }
        }
        assert_eq!(continuous, manual);
    }

    #[test]
    fn skipped_or_repeated_steps_do_not_consume_events() {
        let timeline =
            Timeline::new(2, 3, vec![event(0, 0, [0.4, 0.0]), event(1, 1, [0.2, 0.0])]).unwrap();
        let mut cursor = timeline.cursor();
        assert_eq!(
            cursor.advance(1).unwrap_err(),
            ReplayError::Sequence {
                expected: 0,
                actual: 1
            }
        );
        assert!(cursor.applied_events().is_empty());
        assert_eq!(cursor.advance(0).unwrap(), [[0.4, 0.0], [0.0; 2]]);
        assert_eq!(
            cursor.advance(0).unwrap_err(),
            ReplayError::Sequence {
                expected: 1,
                actual: 0
            }
        );
        assert_eq!(cursor.applied_events(), &timeline.events()[..1]);
        assert_eq!(cursor.advance(1).unwrap(), [[0.4, 0.0], [0.2, 0.0]]);
    }

    #[test]
    fn complete_log_admission_rejects_invalid_boundaries() {
        for count in [0, 1, 5, usize::MAX] {
            assert_eq!(
                Timeline::new(count, 1, vec![]),
                Err(ReplayError::RobotCount)
            );
        }
        for count in [2, 4] {
            assert!(Timeline::new(count, MAX_STEPS, vec![]).is_ok());
        }
        for steps in [0, MAX_STEPS + 1, u64::MAX] {
            assert_eq!(Timeline::new(2, steps, vec![]), Err(ReplayError::Duration));
        }
        assert_eq!(
            Timeline::new(2, 1, vec![event(1, 0, [0.0; 2])]),
            Err(ReplayError::EventStep(0))
        );
        assert_eq!(
            Timeline::new(2, 1, vec![event(0, 2, [0.0; 2])]),
            Err(ReplayError::EventRobot(0))
        );
        for velocity in [
            [-0.01, 0.0],
            [0.4001, 0.0],
            [0.0, -0.4001],
            [0.0, 0.4001],
            [f64::NAN, 0.0],
            [0.0, f64::INFINITY],
            [f64::NEG_INFINITY, 0.0],
        ] {
            assert_eq!(
                Timeline::new(2, 1, vec![event(0, 0, velocity)]),
                Err(ReplayError::EventVelocity(0))
            );
        }
        assert_eq!(
            Timeline::new(2, 3, vec![event(2, 0, [0.0; 2]), event(1, 1, [0.0; 2])]),
            Err(ReplayError::EventOrder(1))
        );
        assert_eq!(
            Timeline::new(
                2,
                3,
                vec![
                    event(1, 0, [0.0; 2]),
                    event(1, 1, [0.0; 2]),
                    event(1, 0, [0.1, 0.0])
                ]
            ),
            Err(ReplayError::DuplicateEvent(2))
        );
        let events = (0..MAX_EVENTS)
            .map(|step| event(step as u64, 0, [0.0; 2]))
            .collect::<Vec<_>>();
        assert!(Timeline::new(2, MAX_STEPS, events.clone()).is_ok());
        let mut too_many = events;
        too_many.push(event(MAX_EVENTS as u64, 0, [0.0; 2]));
        assert_eq!(
            Timeline::new(2, MAX_STEPS, too_many),
            Err(ReplayError::EventLimit)
        );
    }

    #[test]
    fn json_admission_checks_schema_unknown_fields_and_complete_document() {
        let timeline = Timeline::new(2, 1, vec![event(0, 1, [0.4, 0.0])]).unwrap();
        let encoded = serde_json::to_vec(&timeline).unwrap();
        assert_eq!(Timeline::from_json_bytes(&encoded).unwrap(), timeline);
        let original = serde_json::to_value(&timeline).unwrap();
        for (key, value) in [
            ("schema_version", json!(2)),
            ("step_nanos", json!(2)),
            ("robot_count", json!(5)),
            ("duration_steps", json!(0)),
            ("extra", json!(false)),
        ] {
            let mut altered = original.clone();
            altered[key] = value;
            assert!(Timeline::from_json_bytes(&serde_json::to_vec(&altered).unwrap()).is_err());
        }
        let mut unknown_event = original;
        unknown_event["events"][0]["extra"] = json!(0);
        assert!(Timeline::from_json_bytes(&serde_json::to_vec(&unknown_event).unwrap()).is_err());
        assert!(Timeline::from_json_bytes(b"{}").is_err());
        let mut trailing = encoded;
        trailing.extend_from_slice(b" {}");
        assert!(Timeline::from_json_bytes(&trailing).is_err());
        assert_eq!(
            Timeline::from_json_bytes(&vec![b' '; MAX_LOG_BYTES + 1]),
            Err(ReplayError::InputLimit)
        );
        assert!(Timeline::from_json_bytes(&vec![b' '; MAX_LOG_BYTES]).is_err());
    }

    #[test]
    fn diagnostics_find_first_step_and_field_including_missing_vs_null() {
        let frame =
            json!({"step": 1, "robots": [{"position_m": [1.0, 2.0, 3.0], "status": "driving"}]});
        assert_eq!(compare_frame(1, &frame, &frame), None);
        let mut changed = frame.clone();
        changed["robots"][0]["position_m"][1] = json!(2.5);
        let difference = compare_frame(1, &frame, &changed).unwrap();
        assert_eq!(difference.path, "/robots/0/position_m/1");
        assert_eq!(difference.expected, Some(json!(2.0)));
        assert_eq!(difference.actual, Some(json!(2.5)));
        let mut second = frame.clone();
        second["step"] = json!(2);
        changed["step"] = json!(2);
        let first = first_difference(&[frame.clone(), second], &[frame.clone(), changed]).unwrap();
        assert_eq!(first.step, 2);
        assert_eq!(first.path, "/robots/0/position_m/1");
        let changed_step = json!({"step": 2, "robots": frame["robots"]});
        assert_eq!(
            compare_frame(2, &frame, &changed_step).unwrap().path,
            "/step"
        );
        assert_eq!(first_difference(&[], &[]), None);
        assert_eq!(
            first_difference(std::slice::from_ref(&frame), std::slice::from_ref(&frame)),
            None
        );
        let missing = first_difference(std::slice::from_ref(&frame), &[]).unwrap();
        assert_eq!(missing.path, "");
        assert_eq!(missing.expected, Some(frame.clone()));
        assert_eq!(missing.actual, None);
        let extra = first_difference(&[], &[frame]).unwrap();
        assert_eq!(extra.expected, None);
        assert!(extra.actual.is_some());
        assert_eq!(first_difference(&[json!(1)], &[json!(2)]).unwrap().step, 1);
        let absent = compare_frame(3, &json!({"a/b~c": null}), &json!({})).unwrap();
        assert_eq!(absent.path, "/a~1b~0c");
        assert_eq!(absent.expected, Some(Value::Null));
        assert_eq!(absent.actual, None);
        assert_eq!(
            compare_frame(4, &json!([0]), &json!([0, null]))
                .unwrap()
                .path,
            "/1"
        );
        assert_eq!(
            compare_frame(5, &json!({"z": 1}), &json!([1]))
                .unwrap()
                .path,
            ""
        );
    }

    #[test]
    fn errors_explain_the_rejected_contract() {
        let errors = [
            (ReplayError::Schema, "command schema_version must be 1"),
            (
                ReplayError::StepDuration,
                "command step_nanos must be 1000000",
            ),
            (ReplayError::RobotCount, "command robot_count must be 2..=4"),
            (
                ReplayError::Duration,
                "command duration_steps must be 1..=20000",
            ),
            (ReplayError::EventLimit, "command log exceeds 4096 events"),
            (
                ReplayError::EventStep(7),
                "event 7 is outside the simulation duration",
            ),
            (
                ReplayError::EventRobot(7),
                "event 7 addresses an absent robot",
            ),
            (
                ReplayError::EventVelocity(7),
                "event 7 is outside finite forward/yaw bounds",
            ),
            (
                ReplayError::EventOrder(7),
                "event 7 precedes an earlier event step",
            ),
            (
                ReplayError::DuplicateEvent(7),
                "event 7 repeats a robot at the same step",
            ),
            (ReplayError::InputLimit, "command JSON exceeds 1 MiB"),
            (
                ReplayError::Json("syntax".into()),
                "invalid command JSON: syntax",
            ),
            (
                ReplayError::Sequence {
                    expected: 1,
                    actual: 3,
                },
                "expected command step 1, received 3",
            ),
            (ReplayError::Finished, "command timeline is complete"),
        ];
        for (error, expected) in errors {
            assert_eq!(error.to_string(), expected);
        }
    }
}
